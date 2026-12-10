// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty
//! Windows implementations. Files under the user's profile are private to them by the profile's
//! own access control; there are no FIFOs to block on, and directories cannot be flushed.

use std::fs::{File, OpenOptions};
use std::io;
use std::os::windows::fs::{MetadataExt, OpenOptionsExt};
use std::path::Path;
use std::time::Duration;

#[cfg(test)]
#[path = "windows/driver_tests.rs"]
mod driver_tests;

/// Opens a reparse point (a link) itself rather than its target.
const FILE_FLAG_OPEN_REPARSE_POINT: u32 = 0x0020_0000;
const FILE_ATTRIBUTE_REPARSE_POINT: u32 = 0x0400;
/// Another process (often a virus scanner) briefly holds the file: worth retrying.
const ERROR_ACCESS_DENIED: i32 = 5;
const ERROR_SHARING_VIOLATION: i32 = 32;

pub fn dylib_open(path: &Path) -> *mut std::ffi::c_void {
    use std::os::windows::ffi::OsStrExt;
    let wide: Vec<u16> = path.as_os_str().encode_wide().chain([0]).collect();
    // SAFETY: a NUL-terminated wide string.
    unsafe { windows_sys::Win32::System::LibraryLoader::LoadLibraryW(wide.as_ptr()) as _ }
}

pub fn dylib_symbol(lib: *mut std::ffi::c_void, name: &std::ffi::CStr) -> *mut std::ffi::c_void {
    // SAFETY: a module handle from LoadLibraryW and a NUL-terminated name.
    unsafe {
        windows_sys::Win32::System::LibraryLoader::GetProcAddress(lib as _, name.as_ptr().cast())
            .map_or(std::ptr::null_mut(), |f| f as *mut std::ffi::c_void)
    }
}

pub fn dylib_close(lib: *mut std::ffi::c_void) {
    // SAFETY: a module handle from LoadLibraryW, freed once.
    unsafe { windows_sys::Win32::Foundation::FreeLibrary(lib as _) };
}

pub fn open_read_nofollow(path: &Path) -> io::Result<File> {
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(FILE_FLAG_OPEN_REPARSE_POINT)
        .open(path)?;
    if file.metadata()?.file_attributes() & FILE_ATTRIBUTE_REPARSE_POINT != 0 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "refusing to follow a link",
        ));
    }
    Ok(file)
}

pub fn open_read_nonblocking(path: &Path) -> io::Result<File> {
    File::open(path)
}

pub fn create_private(path: &Path) -> io::Result<File> {
    OpenOptions::new()
        .write(true)
        .create_new(true)
        .custom_flags(FILE_FLAG_OPEN_REPARSE_POINT)
        .open(path)
}

pub fn create_private_dir_all(path: &Path) -> io::Result<()> {
    std::fs::create_dir_all(path)
}

pub fn sync_file(path: &Path) -> io::Result<()> {
    // flushing needs a handle with write access
    OpenOptions::new().write(true).open(path)?.sync_all()
}

pub fn sync_dir(_dir: &Path) -> io::Result<()> {
    Ok(())
}

pub fn disk_space(_file: &File, path: &Path) -> io::Result<super::fs::DiskSpace> {
    use std::os::windows::ffi::OsStrExt;
    use windows_sys::Win32::Storage::FileSystem::GetDiskFreeSpaceExW;
    let dir = super::fs::parent_dir(path);
    let mut dir: Vec<u16> = dir.as_os_str().encode_wide().collect();
    // Network share roots require a trailing separator, including when the file is at the root.
    if !dir.ends_with(&[u16::from(b'\\')]) && !dir.ends_with(&[u16::from(b'/')]) {
        dir.push(u16::from(b'\\'));
    }
    dir.push(0);
    let (mut available, mut capacity) = (0, 0);
    // SAFETY: a terminated directory name and valid result pointers.
    if unsafe {
        GetDiskFreeSpaceExW(
            dir.as_ptr(),
            &mut available,
            &mut capacity,
            std::ptr::null_mut(),
        )
    } == 0
    {
        return Err(io::Error::last_os_error());
    }
    Ok(super::fs::DiskSpace {
        available,
        capacity,
    })
}

fn retrying<T>(mut op: impl FnMut() -> io::Result<T>) -> io::Result<T> {
    let mut wait = Duration::from_millis(10);
    loop {
        match op() {
            Err(e)
                if matches!(
                    e.raw_os_error(),
                    Some(ERROR_ACCESS_DENIED | ERROR_SHARING_VIOLATION)
                ) && wait < Duration::from_secs(1) =>
            {
                std::thread::sleep(wait);
                wait *= 2;
            }
            other => return other,
        }
    }
}

pub fn rename_replacing(from: &Path, to: &Path) -> io::Result<bool> {
    // Prefer a write-through rename, retrying briefly past transient readers before falling back
    // to std::fs::rename (which uses NTFS POSIX semantics when a reader holds `to` open with
    // delete sharing).
    let mut wait = Duration::from_millis(1);
    for attempt in 0..4 {
        match move_file_write_through(from, to) {
            Ok(()) => return Ok(true),
            Err(e)
                if attempt < 3
                    && matches!(
                        e.raw_os_error(),
                        Some(ERROR_ACCESS_DENIED | ERROR_SHARING_VIOLATION)
                    ) =>
            {
                std::thread::sleep(wait);
                wait *= 2;
            }
            Err(_) => break,
        }
    }
    retrying(|| rename_replacing_once(from, to))
}

/// Renames `from` over `to`, preferring a write-through `MoveFileExW` rename. When a concurrent
/// reader holds `to` open with delete sharing, Windows does not support write-through replacement
/// over the open handle, so this falls back to `std::fs::rename` (which replaces atomically via
/// NTFS POSIX semantics after the staged file has already been flushed).
pub fn rename_replacing_once(from: &Path, to: &Path) -> io::Result<bool> {
    if move_file_write_through(from, to).is_ok() {
        return Ok(true);
    }
    let read_only = std::fs::symlink_metadata(to)
        .is_ok_and(|m| !m.file_type().is_symlink() && m.permissions().readonly());
    if read_only {
        set_read_only(to, false)?;
    }
    match std::fs::rename(from, to) {
        Ok(()) => Ok(true),
        Err(e) => {
            if read_only {
                let _ = set_read_only(to, true);
            }
            Err(e)
        }
    }
}

fn move_file_write_through(from: &Path, to: &Path) -> io::Result<()> {
    use std::os::windows::ffi::OsStrExt;
    use windows_sys::Win32::Storage::FileSystem::{
        MoveFileExW, MOVEFILE_REPLACE_EXISTING, MOVEFILE_WRITE_THROUGH,
    };
    // verbatim, as the standard library passes paths, so that long ones work too
    let wide = |p: &Path| -> io::Result<Vec<u16>> {
        let full = std::path::absolute(p)?;
        let text = full.as_os_str().to_string_lossy();
        let prefix = if text.starts_with(r"\\?\") || text.starts_with(r"\\.\") {
            ""
        } else if text.starts_with(r"\\") {
            r"\\?\UNC"
        } else {
            r"\\?\"
        };
        let skip = if prefix == r"\\?\UNC" { 1 } else { 0 };
        Ok(prefix
            .encode_utf16()
            .chain(full.as_os_str().encode_wide().skip(skip))
            .chain([0])
            .collect())
    };
    // a read-only regular file is replaced too, as by moving it aside: its attribute is cleared,
    // and set again should the rename fail
    let read_only = std::fs::symlink_metadata(to)
        .is_ok_and(|m| !m.file_type().is_symlink() && m.permissions().readonly());
    if read_only {
        set_read_only(to, false)?;
    }
    let (from_wide, to_wide) = (wide(from)?, wide(to)?);
    // SAFETY: two NUL-terminated wide strings.
    let moved = unsafe {
        MoveFileExW(
            from_wide.as_ptr(),
            to_wide.as_ptr(),
            MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH,
        )
    };
    if moved != 0 {
        Ok(())
    } else {
        let err = io::Error::last_os_error();
        if read_only {
            let _ = set_read_only(to, true);
        }
        Err(err)
    }
}

fn set_read_only(path: &Path, read_only: bool) -> io::Result<()> {
    let mut permissions = std::fs::metadata(path)?.permissions();
    permissions.set_readonly(read_only);
    std::fs::set_permissions(path, permissions)
}

pub struct FileLock(File);

impl Drop for FileLock {
    fn drop(&mut self) {
        use std::os::windows::io::AsRawHandle;
        use windows_sys::Win32::Storage::FileSystem::UnlockFileEx;
        use windows_sys::Win32::System::IO::OVERLAPPED;
        // SAFETY: an open file handle owned by this guard and a zeroed OVERLAPPED struct.
        unsafe {
            let mut ov: OVERLAPPED = std::mem::zeroed();
            let _ = UnlockFileEx(self.0.as_raw_handle() as HANDLE, 0, 1, 0, &mut ov);
        }
    }
}

pub fn lock_file(path: &Path) -> io::Result<FileLock> {
    use std::os::windows::io::AsRawHandle;
    use windows_sys::Win32::Storage::FileSystem::{
        LockFileEx, FILE_SHARE_DELETE, FILE_SHARE_READ, FILE_SHARE_WRITE, LOCKFILE_EXCLUSIVE_LOCK,
    };
    use windows_sys::Win32::System::IO::OVERLAPPED;
    let file = retrying(|| {
        OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .share_mode(FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE)
            .custom_flags(FILE_FLAG_OPEN_REPARSE_POINT)
            .open(path)
    })?;
    if file.metadata()?.file_attributes() & FILE_ATTRIBUTE_REPARSE_POINT != 0 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "lock path is a link",
        ));
    }
    // SAFETY: an open file handle owned by `file` and a zeroed OVERLAPPED struct.
    let ok = unsafe {
        let mut ov: OVERLAPPED = std::mem::zeroed();
        LockFileEx(
            file.as_raw_handle() as HANDLE,
            LOCKFILE_EXCLUSIVE_LOCK,
            0,
            1,
            0,
            &mut ov,
        )
    };
    if ok == 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(FileLock(file))
}

pub fn swap_dir(stage: &Path, dir: &Path, exists: bool) -> io::Result<()> {
    if !exists {
        if dir.exists() {
            return Err(io::Error::from(io::ErrorKind::AlreadyExists));
        }
        return retrying(|| std::fs::rename(stage, dir));
    }
    // no atomic exchange for directories: move the old aside, the new in, the old into the stage;
    // a failure in the middle puts the old back
    let aside = dir.with_extension(format!("old-{}", std::process::id()));
    retrying(|| std::fs::rename(dir, &aside))?;
    if let Err(e) = retrying(|| std::fs::rename(stage, dir)) {
        let _ = std::fs::rename(&aside, dir);
        return Err(e);
    }
    retrying(|| std::fs::rename(&aside, stage))
}

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::OnceLock;

use windows_sys::Win32::Foundation::{
    CloseHandle, GetLastError, ERROR_ALREADY_EXISTS, ERROR_FILE_NOT_FOUND, HANDLE,
    INVALID_HANDLE_VALUE,
};
use windows_sys::Win32::System::Memory::{
    CreateFileMappingW, MapViewOfFile, OpenFileMappingW, UnmapViewOfFile, VirtualQuery,
    FILE_MAP_ALL_ACCESS, FILE_MAP_READ, MEMORY_BASIC_INFORMATION, MEMORY_MAPPED_VIEW_ADDRESS,
    PAGE_READWRITE,
};
use windows_sys::Win32::System::Performance::{QueryPerformanceCounter, QueryPerformanceFrequency};
use windows_sys::Win32::System::Threading::{
    CreateEventW, CreateMutexW, OpenEventW, ResetEvent, SetEvent, WaitForSingleObject,
};

/// SYNCHRONIZE: waiting on an object is all a reader needs.
const SYNCHRONIZE: u32 = 0x0010_0000;

/// The update events, one per parity of the counter: publish n sets `update{n % 2}` and resets the
/// other, so a reader that saw n waits on `update{(n + 1) % 2}` and every waiter wakes (one
/// auto-reset event would release a single waiter per publish). The SteamVR driver opens the same
/// names (driver/src/shm_client.cpp).
const UPDATE_EVENTS: [&str; 2] = ["update0", "update1"];

/// Upper bound on one blocking wait between counter rechecks.
const WAIT_SLICE_MS: u64 = 10;

pub fn now_ns() -> u64 {
    static FREQUENCY: OnceLock<u64> = OnceLock::new();
    let frequency = *FREQUENCY.get_or_init(|| {
        let mut f = 0i64;
        // SAFETY: valid out-pointer; never fails on Windows XP and later.
        unsafe { QueryPerformanceFrequency(&mut f) };
        f.max(1) as u64
    });
    let mut ticks = 0i64;
    // SAFETY: valid out-pointer.
    unsafe { QueryPerformanceCounter(&mut ticks) };
    super::ticks_to_ns(ticks.max(0) as u64, frequency)
}

fn wide(s: &str) -> Vec<u16> {
    s.encode_utf16().chain([0]).collect()
}

/// The single component after "/", as on Linux.
fn component(name: &str) -> io::Result<&str> {
    name.strip_prefix('/')
        .filter(|s| !s.is_empty() && !s.contains(['/', '\\']) && *s != "." && *s != "..")
        .ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "shared-memory name must be / followed by a single name",
            )
        })
}

/// The kernel object names for `component`, private to this logon session.
fn object_name(kind: &str, component: &str) -> Vec<u16> {
    wide(&format!("Local\\cv1touch-{kind}-{component}"))
}

/// Bytes mapped at `view`.
fn mapped_len(view: *const std::ffi::c_void) -> usize {
    // SAFETY: zeroed is a valid MEMORY_BASIC_INFORMATION; valid out-pointer and size.
    unsafe {
        let mut info: MEMORY_BASIC_INFORMATION = std::mem::zeroed();
        if VirtualQuery(
            view,
            &mut info,
            std::mem::size_of::<MEMORY_BASIC_INFORMATION>(),
        ) == 0
        {
            return 0;
        }
        info.RegionSize
    }
}

struct Handle(HANDLE);

impl Drop for Handle {
    fn drop(&mut self) {
        if !self.0.is_null() {
            // SAFETY: a handle we opened, closed once.
            unsafe { CloseHandle(self.0) };
        }
    }
}

pub struct OwnedSegment {
    ptr: *mut u8,
    _mapping: Handle,
    events: [Handle; 2],
    _owner: Handle,
}

// SAFETY: a shared mapping; callers synchronise access to its contents.
unsafe impl Send for OwnedSegment {}
unsafe impl Sync for OwnedSegment {}

impl OwnedSegment {
    pub fn create(name: &str, len: usize) -> io::Result<OwnedSegment> {
        let component = component(name)?;
        // SAFETY: Win32 calls with NUL-terminated names; every handle is owned by a Handle.
        unsafe {
            // only owners hold this mutex: if it exists, a live process (this one included) owns
            // the name; a crashed owner's handle closed with it
            let owner = Handle(CreateMutexW(
                std::ptr::null(),
                1,
                object_name("owner", component).as_ptr(),
            ));
            if owner.0.is_null() {
                return Err(io::Error::last_os_error());
            }
            if GetLastError() == ERROR_ALREADY_EXISTS {
                return Err(io::Error::new(
                    io::ErrorKind::WouldBlock,
                    "another process owns this shared memory",
                ));
            }
            let mapping = Handle(CreateFileMappingW(
                INVALID_HANDLE_VALUE,
                std::ptr::null(),
                PAGE_READWRITE,
                (len as u64 >> 32) as u32,
                len as u32,
                object_name("shm", component).as_ptr(),
            ));
            if mapping.0.is_null() {
                return Err(io::Error::last_os_error());
            }
            // a reader's view can keep an earlier owner's section alive: it is reused, zeroed
            let reused = GetLastError() == ERROR_ALREADY_EXISTS;
            let view = MapViewOfFile(mapping.0, FILE_MAP_ALL_ACCESS, 0, 0, len);
            if view.Value.is_null() {
                return Err(io::Error::last_os_error());
            }
            if reused {
                if mapped_len(view.Value) < len {
                    UnmapViewOfFile(view);
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "an earlier shared-memory section is too small",
                    ));
                }
                std::ptr::write_bytes(view.Value as *mut u8, 0, len);
            }
            let events = UPDATE_EVENTS.map(|kind| {
                // a manual-reset event, possibly left signalled by a reader's open handle
                let event = Handle(CreateEventW(
                    std::ptr::null(),
                    1,
                    0,
                    object_name(kind, component).as_ptr(),
                ));
                if !event.0.is_null() {
                    ResetEvent(event.0);
                }
                event
            });
            Ok(OwnedSegment {
                ptr: view.Value as *mut u8,
                _mapping: mapping,
                events,
                _owner: owner,
            })
        }
    }

    pub fn ptr(&self) -> *mut u8 {
        self.ptr
    }

    pub fn wake(&self, word: *mut u32) {
        // SAFETY: the counter is inside our live mapping.
        let n = unsafe { AtomicU32::from_ptr(word) }.load(Ordering::Acquire) as usize;
        let (now, next) = (&self.events[n % 2], &self.events[(n + 1) % 2]);
        // SAFETY: our event handles (null ones are skipped).
        unsafe {
            if !now.0.is_null() {
                SetEvent(now.0);
            }
            if !next.0.is_null() {
                ResetEvent(next.0);
            }
        }
    }

    /// Named objects have no unlink: the name goes with the last handle on the segment.
    pub fn unlink(&self) {}
}

impl Drop for OwnedSegment {
    fn drop(&mut self) {
        // SAFETY: our view; the handles close after.
        unsafe {
            UnmapViewOfFile(MEMORY_MAPPED_VIEW_ADDRESS {
                Value: self.ptr as *mut std::ffi::c_void,
            })
        };
    }
}

pub struct OpenedSegment {
    ptr: *mut u8,
    _mapping: Handle,
    events: [Handle; 2],
}

// SAFETY: a read-only shared mapping.
unsafe impl Send for OpenedSegment {}
unsafe impl Sync for OpenedSegment {}

impl OpenedSegment {
    pub fn open(name: &str, len: usize) -> Result<OpenedSegment, super::shm::OpenError> {
        use super::shm::OpenError;
        let component = component(name).map_err(OpenError::Io)?;
        // SAFETY: Win32 calls with NUL-terminated names; every handle is owned by a Handle.
        unsafe {
            let mapping = Handle(OpenFileMappingW(
                FILE_MAP_READ,
                0,
                object_name("shm", component).as_ptr(),
            ));
            if mapping.0.is_null() {
                return Err(if GetLastError() == ERROR_FILE_NOT_FOUND {
                    OpenError::NotFound
                } else {
                    OpenError::Io(io::Error::last_os_error())
                });
            }
            let view = MapViewOfFile(mapping.0, FILE_MAP_READ, 0, 0, 0);
            if view.Value.is_null() {
                return Err(OpenError::Io(io::Error::last_os_error()));
            }
            if mapped_len(view.Value) < len {
                UnmapViewOfFile(view);
                return Err(OpenError::TooSmall);
            }
            let events = UPDATE_EVENTS.map(|kind| {
                Handle(OpenEventW(
                    SYNCHRONIZE,
                    0,
                    object_name(kind, component).as_ptr(),
                ))
            });
            Ok(OpenedSegment {
                ptr: view.Value as *mut u8,
                _mapping: mapping,
                events,
            })
        }
    }

    pub fn ptr(&self) -> *mut u8 {
        self.ptr
    }

    /// Two publishes between the counter check and the wait leave the awaited event reset, so
    /// the wait runs in bounded slices that recheck the counter.
    pub fn wait(&self, word: *mut u32, last_seen: u32, timeout_ns: u64) {
        // SAFETY: the counter is inside the live mapping.
        let counter = unsafe { AtomicU32::from_ptr(word) };
        let event = &self.events[(last_seen as usize + 1) % 2];
        let mut left = timeout_ns.div_ceil(1_000_000);
        while left > 0 && counter.load(Ordering::Acquire) == last_seen {
            let ms = left.min(WAIT_SLICE_MS);
            left -= ms;
            if event.0.is_null() {
                std::thread::sleep(Duration::from_millis(ms));
            } else {
                // SAFETY: our event handle.
                unsafe { WaitForSingleObject(event.0, ms as u32) };
            }
        }
    }
}

impl Drop for OpenedSegment {
    fn drop(&mut self) {
        // SAFETY: our view; the handles close after.
        unsafe {
            UnmapViewOfFile(MEMORY_MAPPED_VIEW_ADDRESS {
                Value: self.ptr as *mut std::ffi::c_void,
            })
        };
    }
}

use windows_sys::Win32::Foundation::{
    LocalFree, ERROR_BROKEN_PIPE, ERROR_IO_PENDING, ERROR_NO_DATA, ERROR_PIPE_BUSY,
    ERROR_PIPE_CONNECTED, ERROR_SEM_TIMEOUT, GENERIC_READ, GENERIC_WRITE, WAIT_TIMEOUT,
};
use windows_sys::Win32::Security::Authorization::{
    ConvertSidToStringSidW, ConvertStringSecurityDescriptorToSecurityDescriptorW, GetSecurityInfo,
    SE_KERNEL_OBJECT,
};
use windows_sys::Win32::Security::{
    EqualSid, GetTokenInformation, TokenUser, OWNER_SECURITY_INFORMATION, PSECURITY_DESCRIPTOR,
    PSID, SECURITY_ATTRIBUTES, TOKEN_QUERY, TOKEN_USER,
};
use windows_sys::Win32::Storage::FileSystem::{
    CreateFileW, ReadFile, WriteFile, FILE_FLAG_FIRST_PIPE_INSTANCE, FILE_FLAG_OVERLAPPED,
    OPEN_EXISTING, PIPE_ACCESS_DUPLEX, SECURITY_IDENTIFICATION, SECURITY_SQOS_PRESENT,
};
use windows_sys::Win32::System::Pipes::{
    ConnectNamedPipe, CreateNamedPipeW, WaitNamedPipeW, PIPE_READMODE_BYTE,
    PIPE_REJECT_REMOTE_CLIENTS, PIPE_TYPE_BYTE, PIPE_UNLIMITED_INSTANCES, PIPE_WAIT,
};
use windows_sys::Win32::System::Threading::{GetCurrentProcess, OpenProcessToken, INFINITE};
use windows_sys::Win32::System::IO::{CancelIoEx, GetOverlappedResult, OVERLAPPED};

pub fn runtime_dir() -> std::path::PathBuf {
    super::dirs::get().config
}

/// An exclusive one-byte lock, released when this value is dropped.
///
/// Closing the handle need not release a byte-range lock at once (Windows unlocks it when
/// resources allow), so the same range is unlocked first.
#[derive(Debug)]
pub struct Lock(File);

impl Drop for Lock {
    fn drop(&mut self) {
        use std::os::windows::io::AsRawHandle;
        use windows_sys::Win32::Storage::FileSystem::UnlockFileEx;
        // SAFETY: a zeroed OVERLAPPED is offset 0, the same one-byte range LockFileEx locked.
        let mut overlapped: OVERLAPPED = unsafe { std::mem::zeroed() };
        // SAFETY: `self.0` owns the live synchronous handle. Unlocking finishes before it closes.
        let _ = unsafe { UnlockFileEx(self.0.as_raw_handle() as _, 0, 1, 0, &mut overlapped) };
    }
}

pub fn lock_exclusive(path: &Path) -> io::Result<Lock> {
    use std::os::windows::io::AsRawHandle;
    use windows_sys::Win32::Foundation::ERROR_LOCK_VIOLATION;
    use windows_sys::Win32::Storage::FileSystem::{
        LockFileEx, FILE_SHARE_DELETE, LOCKFILE_EXCLUSIVE_LOCK, LOCKFILE_FAIL_IMMEDIATELY,
    };
    let file = OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .share_mode(FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE)
        .open(path)?;
    // Ownership is a byte-range lock, not a refusal to let editors or scanners open the file.
    // SAFETY: a live synchronous handle and a zeroed offset/event. FAIL_IMMEDIATELY never waits.
    // Drop unlocks this one-byte range before the handle closes, even though the file may be empty.
    let mut overlapped: OVERLAPPED = unsafe { std::mem::zeroed() };
    if unsafe {
        LockFileEx(
            file.as_raw_handle() as _,
            LOCKFILE_EXCLUSIVE_LOCK | LOCKFILE_FAIL_IMMEDIATELY,
            0,
            1,
            0,
            &mut overlapped,
        )
    } == 0
    {
        let error = io::Error::last_os_error();
        return Err(
            if error.raw_os_error() == Some(ERROR_LOCK_VIOLATION as i32) {
                io::Error::new(io::ErrorKind::WouldBlock, "held by another process")
            } else {
                error
            },
        );
    }
    Ok(Lock(file))
}

fn pipe_name(endpoint: &Path) -> io::Result<Vec<u16>> {
    use std::os::windows::ffi::OsStrExt;
    let path: Vec<u16> = endpoint.as_os_str().encode_wide().collect();
    let mut name = super::pipe_name(&path).ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            "endpoint path too long for a pipe name",
        )
    })?;
    name.push(0);
    Ok(name)
}

fn manual_event() -> io::Result<Handle> {
    // SAFETY: an unnamed manual-reset event.
    let event = Handle(unsafe { CreateEventW(std::ptr::null(), 1, 0, std::ptr::null()) });
    if event.0.is_null() {
        return Err(io::Error::last_os_error());
    }
    Ok(event)
}

/// Waits for the overlapped operation on `handle` to finish within `timeout`, cancelling it if
/// it does not; the bytes it moved.
fn finish(handle: HANDLE, ov: &mut OVERLAPPED, timeout: Option<Duration>) -> io::Result<usize> {
    let ms = timeout.map_or(INFINITE, |t| {
        t.as_millis().clamp(1, INFINITE as u128 - 1) as u32
    });
    let mut moved = 0u32;
    // SAFETY: `ov` is the live overlapped structure of an operation on `handle`.
    unsafe {
        if WaitForSingleObject(ov.hEvent, ms) == WAIT_TIMEOUT {
            CancelIoEx(handle, ov);
            GetOverlappedResult(handle, ov, &mut moved, 1);
            return Err(io::Error::from(io::ErrorKind::TimedOut));
        }
        if GetOverlappedResult(handle, ov, &mut moved, 0) == 0 {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(moved as usize)
}

pub struct Connection {
    pipe: Handle,
    event: Handle,
    timeout: Option<Duration>,
}

// SAFETY: pipe handles may be used from any thread.
unsafe impl Send for Connection {}

impl Connection {
    pub fn connect(endpoint: &Path) -> io::Result<Connection> {
        Self::connect_until(endpoint, std::time::Instant::now() + Duration::from_secs(6))
    }

    pub fn connect_until(endpoint: &Path, until: std::time::Instant) -> io::Result<Connection> {
        let name = pipe_name(endpoint)?;
        loop {
            super::ipc::remaining(until)?;
            // SAFETY: a NUL-terminated pipe name; the handle is owned below.
            let pipe = unsafe {
                CreateFileW(
                    name.as_ptr(),
                    GENERIC_READ | GENERIC_WRITE,
                    0,
                    std::ptr::null(),
                    OPEN_EXISTING,
                    // identification only: the server may check who we are, not act as us
                    FILE_FLAG_OVERLAPPED | SECURITY_SQOS_PRESENT | SECURITY_IDENTIFICATION,
                    std::ptr::null_mut(),
                )
            };
            if pipe != INVALID_HANDLE_VALUE {
                let pipe = Handle(pipe);
                served_by(pipe.0, &TokenUserInfo::current()?)?;
                return Ok(Connection {
                    pipe,
                    event: manual_event()?,
                    timeout: None,
                });
            }
            let e = io::Error::last_os_error();
            super::ipc::remaining(until)?;
            if e.raw_os_error() != Some(ERROR_PIPE_BUSY as i32) {
                return Err(e);
            }
            // every instance is busy: wait for the listener to offer the next
            let left = super::ipc::remaining(until)?;
            let ms = left.as_millis().clamp(1, INFINITE as u128 - 1) as u32;
            // SAFETY: a NUL-terminated pipe name.
            if unsafe { WaitNamedPipeW(name.as_ptr(), ms) } == 0 {
                let e = io::Error::last_os_error();
                if e.raw_os_error() == Some(ERROR_SEM_TIMEOUT as i32) {
                    continue;
                }
                return Err(e);
            }
        }
    }

    pub fn set_timeout(&mut self, timeout: Option<Duration>) -> io::Result<()> {
        self.timeout = timeout;
        Ok(())
    }

    pub fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        // SAFETY: zeroed is a valid OVERLAPPED; `buf` outlives the operation, which `finish`
        // completes or cancels before returning.
        unsafe {
            let mut ov: OVERLAPPED = std::mem::zeroed();
            ov.hEvent = self.event.0;
            let len = buf.len().min(u32::MAX as usize) as u32;
            if ReadFile(
                self.pipe.0,
                buf.as_mut_ptr(),
                len,
                std::ptr::null_mut(),
                &mut ov,
            ) == 0
            {
                match GetLastError() {
                    ERROR_IO_PENDING => {}
                    ERROR_BROKEN_PIPE => return Ok(0),
                    e => return Err(io::Error::from_raw_os_error(e as i32)),
                }
            }
            match finish(self.pipe.0, &mut ov, self.timeout) {
                Err(e) if e.raw_os_error() == Some(ERROR_BROKEN_PIPE as i32) => Ok(0),
                other => other,
            }
        }
    }

    pub fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        // SAFETY: as in `read`.
        unsafe {
            let mut ov: OVERLAPPED = std::mem::zeroed();
            ov.hEvent = self.event.0;
            let len = buf.len().min(u32::MAX as usize) as u32;
            if WriteFile(
                self.pipe.0,
                buf.as_ptr(),
                len,
                std::ptr::null_mut(),
                &mut ov,
            ) == 0
                && GetLastError() != ERROR_IO_PENDING
            {
                return Err(io::Error::last_os_error());
            }
            finish(self.pipe.0, &mut ov, self.timeout)
        }
    }

    pub fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// The account this process runs as, from its token.
struct TokenUserInfo {
    // u64s: TOKEN_USER and the SID after it need pointer alignment
    buf: Vec<u64>,
}

impl TokenUserInfo {
    fn current() -> io::Result<TokenUserInfo> {
        // SAFETY: Win32 calls with valid out-pointers into a buffer of the size asked for.
        unsafe {
            let mut token = std::ptr::null_mut();
            if OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &mut token) == 0 {
                return Err(io::Error::last_os_error());
            }
            let token = Handle(token);
            let mut needed = 0u32;
            GetTokenInformation(token.0, TokenUser, std::ptr::null_mut(), 0, &mut needed);
            let mut buf = vec![0u64; (needed as usize).div_ceil(8)];
            if GetTokenInformation(
                token.0,
                TokenUser,
                buf.as_mut_ptr().cast(),
                needed,
                &mut needed,
            ) == 0
            {
                return Err(io::Error::last_os_error());
            }
            Ok(TokenUserInfo { buf })
        }
    }

    fn sid(&self) -> PSID {
        // SAFETY: the buffer holds the TOKEN_USER that GetTokenInformation wrote.
        unsafe { (*(self.buf.as_ptr() as *const TOKEN_USER)).User.Sid }
    }

    fn sid_string(&self) -> io::Result<String> {
        // SAFETY: a valid SID; the string ConvertSidToStringSidW allocates is freed here.
        unsafe {
            let mut text = std::ptr::null_mut();
            if ConvertSidToStringSidW(self.sid(), &mut text) == 0 {
                return Err(io::Error::last_os_error());
            }
            let mut len = 0;
            while *text.add(len) != 0 {
                len += 1;
            }
            let sid = String::from_utf16_lossy(std::slice::from_raw_parts(text, len));
            LocalFree(text.cast());
            Ok(sid)
        }
    }
}

/// Refuses a pipe that `user` does not own. Pipe names are global, so another account could
/// create ours before the daemon does; the daemon makes its user the owner of its pipe, and
/// only an account with the restore privilege can make another account an owner.
fn served_by(pipe: HANDLE, user: &TokenUserInfo) -> io::Result<()> {
    let mut owner: PSID = std::ptr::null_mut();
    let mut descriptor: PSECURITY_DESCRIPTOR = std::ptr::null_mut();
    // SAFETY: an open pipe handle and valid out-pointers; `owner` points into `descriptor`,
    // which is freed after the comparison.
    let ours = unsafe {
        let error = GetSecurityInfo(
            pipe,
            SE_KERNEL_OBJECT,
            OWNER_SECURITY_INFORMATION,
            &mut owner,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            &mut descriptor,
        );
        if error != 0 {
            return Err(io::Error::from_raw_os_error(error as i32));
        }
        let ours = EqualSid(owner, user.sid()) != 0;
        LocalFree(descriptor);
        ours
    };
    if ours {
        Ok(())
    } else {
        Err(io::Error::new(
            io::ErrorKind::PermissionDenied,
            "the pipe belongs to another account",
        ))
    }
}

/// A security descriptor owned by the current user and granting it, and nobody else, full
/// access.
struct UserOnly(PSECURITY_DESCRIPTOR);

impl UserOnly {
    fn new() -> io::Result<UserOnly> {
        let sid = TokenUserInfo::current()?.sid_string()?;
        // SAFETY: a NUL-terminated SDDL string and a valid out-pointer; freed on drop.
        unsafe {
            let sddl = wide(&format!("O:{sid}D:P(A;;GA;;;{sid})"));
            let mut descriptor = std::ptr::null_mut();
            if ConvertStringSecurityDescriptorToSecurityDescriptorW(
                sddl.as_ptr(),
                1,
                &mut descriptor,
                std::ptr::null_mut(),
            ) == 0
            {
                return Err(io::Error::last_os_error());
            }
            Ok(UserOnly(descriptor))
        }
    }
}

impl Drop for UserOnly {
    fn drop(&mut self) {
        // SAFETY: allocated by ConvertStringSecurityDescriptorToSecurityDescriptorW.
        unsafe { LocalFree(self.0) };
    }
}

/// A pipe instance waiting for its client.
struct Pending {
    pipe: Handle,
    event: Handle,
    // boxed: the system writes to it until the connect completes
    ov: Box<OVERLAPPED>,
}

pub struct Listener {
    name: Vec<u16>,
    security: UserOnly,
    pending: Option<Pending>,
}

// SAFETY: pipe handles may be used from any thread.
unsafe impl Send for Listener {}

impl Listener {
    pub fn bind(endpoint: &Path) -> io::Result<Listener> {
        let mut listener = Listener {
            name: pipe_name(endpoint)?,
            security: UserOnly::new()?,
            pending: None,
        };
        listener.offer(true)?;
        Ok(listener)
    }

    /// Creates the next pipe instance and starts waiting for a client on it.
    fn offer(&mut self, first: bool) -> io::Result<()> {
        // a client that opens an instance and closes it before the connect spoils that
        // instance only: offer a fresh one
        loop {
            match self.offer_once(first) {
                Err(e) if e.raw_os_error() == Some(ERROR_NO_DATA as i32) => continue,
                other => return other,
            }
        }
    }

    fn offer_once(&mut self, first: bool) -> io::Result<()> {
        let attributes = SECURITY_ATTRIBUTES {
            nLength: std::mem::size_of::<SECURITY_ATTRIBUTES>() as u32,
            lpSecurityDescriptor: self.security.0,
            bInheritHandle: 0,
        };
        let open_mode = PIPE_ACCESS_DUPLEX
            | FILE_FLAG_OVERLAPPED
            | if first {
                FILE_FLAG_FIRST_PIPE_INSTANCE
            } else {
                0
            };
        // SAFETY: a NUL-terminated name and a valid security descriptor.
        let pipe = unsafe {
            CreateNamedPipeW(
                self.name.as_ptr(),
                open_mode,
                PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT | PIPE_REJECT_REMOTE_CLIENTS,
                PIPE_UNLIMITED_INSTANCES,
                4096,
                4096,
                0,
                &attributes,
            )
        };
        if pipe == INVALID_HANDLE_VALUE {
            let e = io::Error::last_os_error();
            return Err(if first && e.raw_os_error() == Some(ERROR_ACCESS_DENIED) {
                io::Error::new(io::ErrorKind::AddrInUse, "another process listens there")
            } else {
                e
            });
        }
        let pipe = Handle(pipe);
        let event = manual_event()?;
        // SAFETY: zeroed is a valid OVERLAPPED.
        let mut ov: Box<OVERLAPPED> = Box::new(unsafe { std::mem::zeroed() });
        ov.hEvent = event.0;
        // SAFETY: the boxed OVERLAPPED stays put until the connect completes or is cancelled.
        unsafe {
            if ConnectNamedPipe(pipe.0, &mut *ov) == 0 {
                match GetLastError() {
                    ERROR_IO_PENDING => {}
                    // a client arrived between creating and connecting
                    ERROR_PIPE_CONNECTED => {
                        SetEvent(event.0);
                    }
                    e => return Err(io::Error::from_raw_os_error(e as i32)),
                }
            }
        }
        self.pending = Some(Pending { pipe, event, ov });
        Ok(())
    }

    pub fn accept(&mut self, wait: bool) -> io::Result<Connection> {
        if self.pending.is_none() {
            // offering after the last accept failed: try again
            self.offer(false)?;
        }
        let pending = self.pending.as_ref().expect("offered above");
        // SAFETY: the pending instance's event.
        if unsafe { WaitForSingleObject(pending.event.0, if wait { INFINITE } else { 0 }) }
            == WAIT_TIMEOUT
        {
            return Err(io::Error::from(io::ErrorKind::WouldBlock));
        }
        let Pending { pipe, event, .. } = self.pending.take().expect("checked above");
        // the client is served either way; if no instance can be offered now, the next
        // accept tries again and reports why it cannot
        let _ = self.offer(false);
        Ok(Connection {
            pipe,
            event,
            timeout: None,
        })
    }
}

impl Drop for Listener {
    fn drop(&mut self) {
        if let Some(p) = self.pending.as_mut() {
            let mut moved = 0;
            // SAFETY: cancel the pending connect and wait it out before the box is freed.
            unsafe {
                CancelIoEx(p.pipe.0, &*p.ov);
                GetOverlappedResult(p.pipe.0, &*p.ov, &mut moved, 1);
            }
        }
    }
}

use windows_sys::Win32::Devices::DeviceAndDriverInstallation::{
    SetupDiDestroyDeviceInfoList, SetupDiEnumDeviceInterfaces, SetupDiGetClassDevsW,
    SetupDiGetDeviceInterfaceDetailW, DIGCF_DEVICEINTERFACE, DIGCF_PRESENT,
    SP_DEVICE_INTERFACE_DATA, SP_DEVICE_INTERFACE_DETAIL_DATA_W,
};
use windows_sys::Win32::Devices::HumanInterfaceDevice::{
    HidD_FreePreparsedData, HidD_GetFeature, HidD_GetHidGuid, HidD_GetPreparsedData,
    HidD_SetFeature, HidD_SetNumInputBuffers, HidP_GetCaps, HIDP_CAPS, HIDP_STATUS_SUCCESS,
};
use windows_sys::Win32::Foundation::{ERROR_IO_INCOMPLETE, WAIT_OBJECT_0};
use windows_sys::Win32::Storage::FileSystem::{FILE_SHARE_READ, FILE_SHARE_WRITE};
use windows_sys::Win32::System::Threading::WaitForMultipleObjects;

pub struct Waker(Handle);

// SAFETY: event handles may be signalled from any thread.
unsafe impl Send for Waker {}
unsafe impl Sync for Waker {}

impl Waker {
    pub fn new() -> io::Result<Waker> {
        // SAFETY: an unnamed auto-reset event.
        let event = Handle(unsafe { CreateEventW(std::ptr::null(), 0, 0, std::ptr::null()) });
        if event.0.is_null() {
            return Err(io::Error::last_os_error());
        }
        Ok(Waker(event))
    }

    pub fn wake(&self) {
        // SAFETY: our event handle.
        unsafe { SetEvent(self.0 .0) };
    }

    pub fn clear(&self) {
        // SAFETY: our event handle.
        unsafe { ResetEvent(self.0 .0) };
    }
}

/// Reports the HID class driver queues for this handle, beyond the default 32, so a busy moment
/// in the reader drops none.
const HID_INPUT_BUFFERS: u32 = 512;

/// A HID interface opened through the HID class driver, with one read always in flight: a report
/// lands in `buf` as it arrives, and `try_read` takes it and starts the next read.
pub struct HidDevice {
    handle: Handle,
    event: Handle,
    // boxed: the system writes to it until the read completes
    ov: Box<OVERLAPPED>,
    buf: Vec<u8>,
    in_flight: bool,
    ready: Option<usize>,
    /// The error that ended reading (the device unplugged): every later read reports it.
    failed: Option<i32>,
}

// SAFETY: the handles may be used from any thread; the in-flight read's buffers move with it.
unsafe impl Send for HidDevice {}

impl HidDevice {
    pub fn open(path: &Path) -> io::Result<HidDevice> {
        use std::os::windows::ffi::OsStrExt;
        let name: Vec<u16> = path.as_os_str().encode_wide().chain([0]).collect();
        // SAFETY: a NUL-terminated path; the handle is owned below. Sharing as hidapi does lets
        // the engine keep its own handle on the same interface.
        let handle = unsafe {
            CreateFileW(
                name.as_ptr(),
                GENERIC_READ | GENERIC_WRITE,
                FILE_SHARE_READ | FILE_SHARE_WRITE,
                std::ptr::null(),
                OPEN_EXISTING,
                FILE_FLAG_OVERLAPPED,
                std::ptr::null_mut(),
            )
        };
        if handle == INVALID_HANDLE_VALUE {
            return Err(io::Error::last_os_error());
        }
        let handle = Handle(handle);
        let mut caps: HIDP_CAPS = unsafe { std::mem::zeroed() };
        // SAFETY: our device handle; the preparsed data is freed once.
        unsafe {
            let mut data = 0;
            if HidD_GetPreparsedData(handle.0, &mut data) == 0 {
                return Err(io::Error::last_os_error());
            }
            let status = HidP_GetCaps(data, &mut caps);
            HidD_FreePreparsedData(data);
            if status != HIDP_STATUS_SUCCESS {
                return Err(io::Error::other("the HID interface has no capabilities"));
            }
            HidD_SetNumInputBuffers(handle.0, HID_INPUT_BUFFERS);
        }
        HidDevice::from_handle(handle, caps.InputReportByteLength as usize)
    }

    fn from_handle(handle: Handle, input_len: usize) -> io::Result<HidDevice> {
        let mut device = HidDevice {
            handle,
            event: manual_event()?,
            // SAFETY: zeroed is a valid OVERLAPPED.
            ov: Box::new(unsafe { std::mem::zeroed() }),
            buf: vec![0; input_len.max(1)],
            in_flight: false,
            ready: None,
            failed: None,
        };
        device.start_read();
        Ok(device)
    }

    /// Puts the read for the next report in flight, unless one is, or a report is waiting.
    fn start_read(&mut self) {
        if self.in_flight || self.ready.is_some() || self.failed.is_some() {
            return;
        }
        // SAFETY: the boxed OVERLAPPED and `buf` stay put until the read completes or is
        // cancelled (Drop).
        unsafe {
            *self.ov = std::mem::zeroed();
            self.ov.hEvent = self.event.0;
            if ReadFile(
                self.handle.0,
                self.buf.as_mut_ptr(),
                self.buf.len() as u32,
                std::ptr::null_mut(),
                &mut *self.ov,
            ) == 0
            {
                let e = GetLastError();
                if e != ERROR_IO_PENDING {
                    self.failed = Some(e as i32);
                    return;
                }
            }
        }
        self.in_flight = true;
    }

    /// Takes in the read in flight if it has finished.
    fn collect(&mut self) {
        if !self.in_flight {
            return;
        }
        let mut moved = 0u32;
        // SAFETY: the OVERLAPPED of our read on our handle.
        unsafe {
            if GetOverlappedResult(self.handle.0, &*self.ov, &mut moved, 0) == 0 {
                let e = GetLastError();
                if e == ERROR_IO_INCOMPLETE {
                    return;
                }
                self.failed = Some(e as i32);
            } else {
                self.ready = Some(moved as usize);
            }
        }
        self.in_flight = false;
    }

    pub fn wait(
        &mut self,
        waker: &Waker,
        timeout: Option<Duration>,
    ) -> io::Result<crate::platform::hid::Woke> {
        use crate::platform::hid::Woke;
        self.start_read();
        self.collect();
        if self.ready.is_some() || self.failed.is_some() {
            return Ok(Woke {
                report: true,
                waker: false,
            });
        }
        let ms = timeout.map_or(INFINITE, |t| t.as_millis().min(INFINITE as u128 - 1) as u32);
        let handles = [self.event.0, waker.0 .0];
        // SAFETY: two valid handles.
        match unsafe { WaitForMultipleObjects(2, handles.as_ptr(), 0, ms) } {
            WAIT_OBJECT_0 => {
                self.collect();
                Ok(Woke {
                    report: self.ready.is_some() || self.failed.is_some(),
                    waker: false,
                })
            }
            r if r == WAIT_OBJECT_0 + 1 => Ok(Woke {
                report: false,
                waker: true,
            }),
            WAIT_TIMEOUT => Ok(Woke::default()),
            _ => Err(io::Error::last_os_error()),
        }
    }

    pub fn try_read(&mut self, buf: &mut [u8]) -> io::Result<Option<usize>> {
        self.collect();
        if let Some(n) = self.ready.take() {
            let n = n.min(buf.len());
            buf[..n].copy_from_slice(&self.buf[..n]);
            self.start_read();
            return Ok(Some(n));
        }
        if let Some(e) = self.failed {
            return Err(io::Error::from_raw_os_error(e));
        }
        self.start_read();
        Ok(None)
    }
}

impl Drop for HidDevice {
    fn drop(&mut self) {
        if self.in_flight {
            let mut moved = 0;
            // SAFETY: cancel our read and wait it out before its buffers are freed.
            unsafe {
                CancelIoEx(self.handle.0, &*self.ov);
                GetOverlappedResult(self.handle.0, &*self.ov, &mut moved, 1);
            }
        }
    }
}

/// One HID interface opened synchronously for feature reports (HidD_SetFeature / HidD_GetFeature).
/// Windows' HID class driver requires every feature buffer to be at least
/// `FeatureReportByteLength` bytes (69 on Rift CV1 interface 0) even for shorter reports.
pub struct HidFeatureDevice {
    handle: Handle,
    feature_len: usize,
}

// SAFETY: the file handle may move across threads; callers synchronize access via `&mut self`.
unsafe impl Send for HidFeatureDevice {}

impl HidFeatureDevice {
    pub fn open(path: &Path) -> io::Result<HidFeatureDevice> {
        use std::os::windows::ffi::OsStrExt;
        let name: Vec<u16> = path.as_os_str().encode_wide().chain([0]).collect();
        // SAFETY: a NUL-terminated path; the synchronous handle is owned by `Handle` below.
        let handle = unsafe {
            CreateFileW(
                name.as_ptr(),
                GENERIC_READ | GENERIC_WRITE,
                FILE_SHARE_READ | FILE_SHARE_WRITE,
                std::ptr::null(),
                OPEN_EXISTING,
                0,
                std::ptr::null_mut(),
            )
        };
        if handle == INVALID_HANDLE_VALUE {
            return Err(io::Error::last_os_error());
        }
        let handle = Handle(handle);
        let mut caps: HIDP_CAPS = unsafe { std::mem::zeroed() };
        // SAFETY: our device handle; preparsed data is freed once.
        unsafe {
            let mut data = 0;
            if HidD_GetPreparsedData(handle.0, &mut data) == 0 {
                return Err(io::Error::last_os_error());
            }
            let status = HidP_GetCaps(data, &mut caps);
            HidD_FreePreparsedData(data);
            if status != HIDP_STATUS_SUCCESS {
                return Err(io::Error::other("the HID interface has no capabilities"));
            }
        }
        let feature_len = caps.FeatureReportByteLength as usize;
        if feature_len == 0 {
            return Err(io::Error::other("the HID interface has no feature reports"));
        }
        Ok(HidFeatureDevice {
            handle,
            feature_len,
        })
    }

    pub fn set_feature(&mut self, report: &[u8]) -> io::Result<()> {
        if report.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "empty HID feature report",
            ));
        }
        let mut tmp = vec![0u8; report.len().max(self.feature_len)];
        tmp[..report.len()].copy_from_slice(report);
        // SAFETY: `tmp` is at least `FeatureReportByteLength` bytes and `tmp[0]` is the report ID.
        let ok = unsafe { HidD_SetFeature(self.handle.0, tmp.as_ptr().cast(), tmp.len() as u32) };
        if ok == 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }

    pub fn get_feature(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if buf.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "empty HID feature report",
            ));
        }
        let mut tmp = vec![0u8; buf.len().max(self.feature_len)];
        tmp[0] = buf[0];
        // SAFETY: `tmp` is at least `FeatureReportByteLength` bytes and `tmp[0]` names the report.
        let ok =
            unsafe { HidD_GetFeature(self.handle.0, tmp.as_mut_ptr().cast(), tmp.len() as u32) };
        if ok == 0 {
            return Err(io::Error::last_os_error());
        }
        buf.copy_from_slice(&tmp[..buf.len()]);
        Ok(buf.len())
    }
}

/// The HID class's device interfaces present, by path.
pub fn headset_interface(interface: u8) -> Option<std::path::PathBuf> {
    // SAFETY: SetupAPI calls with valid out-pointers; the detail buffer is 8-byte aligned and as
    // large as SetupAPI asked for; the device information set is destroyed once.
    unsafe {
        let mut guid = std::mem::zeroed();
        HidD_GetHidGuid(&mut guid);
        let set = SetupDiGetClassDevsW(
            &guid,
            std::ptr::null(),
            std::ptr::null_mut(),
            DIGCF_PRESENT | DIGCF_DEVICEINTERFACE,
        );
        if set == INVALID_HANDLE_VALUE as isize {
            return None;
        }
        let mut found = None;
        for index in 0.. {
            let mut data: SP_DEVICE_INTERFACE_DATA = std::mem::zeroed();
            data.cbSize = std::mem::size_of::<SP_DEVICE_INTERFACE_DATA>() as u32;
            if SetupDiEnumDeviceInterfaces(set, std::ptr::null(), &guid, index, &mut data) == 0 {
                break;
            }
            let mut size = 0u32;
            SetupDiGetDeviceInterfaceDetailW(
                set,
                &data,
                std::ptr::null_mut(),
                0,
                &mut size,
                std::ptr::null_mut(),
            );
            if size == 0 {
                continue;
            }
            let mut storage = vec![0u64; (size as usize).div_ceil(8)];
            let detail = storage.as_mut_ptr() as *mut SP_DEVICE_INTERFACE_DETAIL_DATA_W;
            (*detail).cbSize = std::mem::size_of::<SP_DEVICE_INTERFACE_DETAIL_DATA_W>() as u32;
            if SetupDiGetDeviceInterfaceDetailW(
                set,
                &data,
                detail,
                size,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            ) == 0
            {
                continue;
            }
            let path = std::ptr::addr_of!((*detail).DevicePath) as *const u16;
            let mut len = 0;
            while *path.add(len) != 0 {
                len += 1;
            }
            let path = String::from_utf16_lossy(std::slice::from_raw_parts(path, len));
            if super::hid::is_headset_path(&path, interface) {
                found = Some(std::path::PathBuf::from(path));
                break;
            }
        }
        SetupDiDestroyDeviceInfoList(set);
        found
    }
}

/// The console's control events, set into a manual-reset event by the handler.
pub struct ShutdownRequests;

pub fn wait_wakers(
    a: &Waker,
    b: &Waker,
    timeout: Option<Duration>,
) -> io::Result<crate::platform::hid::Woke> {
    use crate::platform::hid::Woke;
    let ms = timeout.map_or(INFINITE, |t| t.as_millis().min(INFINITE as u128 - 1) as u32);
    let handles = [a.0 .0, b.0 .0];
    // SAFETY: two valid event handles.
    match unsafe { WaitForMultipleObjects(2, handles.as_ptr(), 0, ms) } {
        WAIT_OBJECT_0 => Ok(Woke {
            report: true,
            waker: false,
        }),
        r if r == WAIT_OBJECT_0 + 1 => Ok(Woke {
            report: false,
            waker: true,
        }),
        WAIT_TIMEOUT => Ok(Woke::default()),
        _ => Err(io::Error::last_os_error()),
    }
}

/// A COM port opened for overlapped I/O: one read and one write may be under way at once.
pub struct SerialPort {
    handle: Handle,
    read: std::sync::Mutex<Handle>,
    write: std::sync::Mutex<Handle>,
}

// SAFETY: the handle may be used from any thread; each operation's event is behind its lock.
unsafe impl Send for SerialPort {}
unsafe impl Sync for SerialPort {}

impl SerialPort {
    pub fn open(path: &Path) -> io::Result<SerialPort> {
        use std::os::windows::ffi::OsStrExt;
        use windows_sys::Win32::Devices::Communication::{
            EscapeCommFunction, GetCommState, PurgeComm, SetCommState, SetCommTimeouts,
            COMMTIMEOUTS, DCB, NOPARITY, ONESTOPBIT, PURGE_RXCLEAR, PURGE_TXCLEAR, SETDTR,
        };
        let name: Vec<u16> = path.as_os_str().encode_wide().chain([0]).collect();
        // SAFETY: a NUL-terminated path; the handle is owned below.
        let handle = unsafe {
            CreateFileW(
                name.as_ptr(),
                GENERIC_READ | GENERIC_WRITE,
                0,
                std::ptr::null(),
                OPEN_EXISTING,
                FILE_FLAG_OVERLAPPED,
                std::ptr::null_mut(),
            )
        };
        if handle == INVALID_HANDLE_VALUE {
            return Err(io::Error::last_os_error());
        }
        let handle = Handle(handle);
        // SAFETY: our port handle and structures of the stated sizes.
        unsafe {
            let mut dcb: DCB = std::mem::zeroed();
            dcb.DCBlength = std::mem::size_of::<DCB>() as u32;
            if GetCommState(handle.0, &mut dcb) == 0 {
                return Err(io::Error::last_os_error());
            }
            dcb.BaudRate = 115200;
            dcb.ByteSize = 8;
            dcb.Parity = NOPARITY;
            dcb.StopBits = ONESTOPBIT;
            // fBinary, DTR and RTS on (DTR_CONTROL_ENABLE, RTS_CONTROL_ENABLE), no flow control
            dcb._bitfield = 1 | (1 << 4) | (1 << 12);
            if SetCommState(handle.0, &dcb) == 0 {
                return Err(io::Error::last_os_error());
            }
            // a read returns what has come, or waits up to 100 ms for the first byte
            let timeouts = COMMTIMEOUTS {
                ReadIntervalTimeout: u32::MAX,
                ReadTotalTimeoutMultiplier: u32::MAX,
                ReadTotalTimeoutConstant: 100,
                WriteTotalTimeoutMultiplier: 0,
                WriteTotalTimeoutConstant: 1000,
            };
            if SetCommTimeouts(handle.0, &timeouts) == 0 {
                return Err(io::Error::last_os_error());
            }
            if EscapeCommFunction(handle.0, SETDTR) == 0 {
                return Err(io::Error::last_os_error());
            }
            // what came before this open is stale
            if PurgeComm(handle.0, PURGE_RXCLEAR | PURGE_TXCLEAR) == 0 {
                return Err(io::Error::last_os_error());
            }
        }
        Ok(SerialPort {
            handle,
            read: std::sync::Mutex::new(manual_event()?),
            write: std::sync::Mutex::new(manual_event()?),
        })
    }

    pub fn read(&self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        let event = self.read.lock().unwrap();
        // SAFETY: zeroed is a valid OVERLAPPED; it and `buf` outlive the read, which `finish`
        // completes or cancels and waits out before returning.
        unsafe {
            let mut ov: OVERLAPPED = std::mem::zeroed();
            ov.hEvent = event.0;
            if ReadFile(
                self.handle.0,
                buf.as_mut_ptr(),
                buf.len() as u32,
                std::ptr::null_mut(),
                &mut ov,
            ) == 0
                && GetLastError() != ERROR_IO_PENDING
            {
                return Err(io::Error::last_os_error());
            }
            match finish(
                self.handle.0,
                &mut ov,
                Some(timeout + Duration::from_millis(100)),
            ) {
                Err(e) if e.kind() == io::ErrorKind::TimedOut => Ok(0),
                r => r,
            }
        }
    }

    pub fn write_all(&self, data: &[u8]) -> io::Result<()> {
        let event = self.write.lock().unwrap();
        // SAFETY: as in `read`.
        unsafe {
            let mut ov: OVERLAPPED = std::mem::zeroed();
            ov.hEvent = event.0;
            if WriteFile(
                self.handle.0,
                data.as_ptr(),
                data.len() as u32,
                std::ptr::null_mut(),
                &mut ov,
            ) == 0
                && GetLastError() != ERROR_IO_PENDING
            {
                return Err(io::Error::last_os_error());
            }
            if finish(self.handle.0, &mut ov, Some(Duration::from_secs(2)))? != data.len() {
                return Err(io::ErrorKind::WriteZero.into());
            }
        }
        Ok(())
    }
}

/// The COM ports of USB devices `vendor`:`product`: the nodes whose name ends in "(COMn)", with
/// the name each reported on the bus.
pub fn serial_ports(
    vendor: u16,
    product: u16,
) -> io::Result<Vec<crate::platform::serial::Candidate>> {
    let mut found = Vec::new();
    usb_devices_each(vendor, Some("USB"), |devinst, _, node| {
        if node.product != product {
            return;
        }
        let Some(port) = node
            .name
            .rsplit_once("(COM")
            .and_then(|(_, n)| n.strip_suffix(')'))
            .filter(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
        else {
            return;
        };
        found.push(crate::platform::serial::Candidate {
            path: format!(r"\\.\COM{port}").into(),
            name: bus_reported_name(devinst).unwrap_or_default(),
        });
    })?;
    Ok(found)
}

fn bus_reported_name(devinst: u32) -> Option<String> {
    use windows_sys::Win32::Devices::{
        DeviceAndDriverInstallation::{CM_Get_DevNode_PropertyW, CR_SUCCESS},
        Properties::{DEVPKEY_Device_BusReportedDeviceDesc, DEVPROP_TYPE_STRING},
    };
    let mut buf = [0u16; 256];
    let (mut kind, mut size) = (0u32, std::mem::size_of_val(&buf) as u32);
    // SAFETY: a string property into a buffer of the stated size in bytes.
    let result = unsafe {
        CM_Get_DevNode_PropertyW(
            devinst,
            &DEVPKEY_Device_BusReportedDeviceDesc,
            &mut kind,
            buf.as_mut_ptr().cast(),
            &mut size,
            0,
        )
    };
    if result != CR_SUCCESS || kind != DEVPROP_TYPE_STRING {
        return None;
    }
    let len = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
    Some(String::from_utf16_lossy(&buf[..len]))
}

static SHUTDOWN_EVENT: OnceLock<usize> = OnceLock::new();
static SHUTDOWN_KIND: AtomicU32 = AtomicU32::new(u32::MAX);

unsafe extern "system" fn console_control(kind: u32) -> windows_sys::Win32::Foundation::BOOL {
    use windows_sys::Win32::System::Console::{
        CTRL_CLOSE_EVENT, CTRL_LOGOFF_EVENT, CTRL_SHUTDOWN_EVENT,
    };
    let Some(&event) = SHUTDOWN_EVENT.get() else {
        return 0;
    };
    SHUTDOWN_KIND.store(kind, Ordering::Release);
    // SAFETY: the event lives as long as the process.
    unsafe { SetEvent(event as HANDLE) };
    if matches!(
        kind,
        CTRL_CLOSE_EVENT | CTRL_LOGOFF_EVENT | CTRL_SHUTDOWN_EVENT
    ) {
        // Windows ends the process when this returns: hold it while the daemon cleans up (the
        // process exits from main; the system gives up after a few seconds)
        std::thread::sleep(Duration::from_secs(10));
    }
    1
}

impl ShutdownRequests {
    pub fn take() -> io::Result<ShutdownRequests> {
        use windows_sys::Win32::System::Console::SetConsoleCtrlHandler;
        if SHUTDOWN_EVENT.get().is_none() {
            // SAFETY: an unnamed manual-reset event, kept for the life of the process.
            let event = unsafe { CreateEventW(std::ptr::null(), 1, 0, std::ptr::null()) };
            if event.is_null() {
                return Err(io::Error::last_os_error());
            }
            let _ = SHUTDOWN_EVENT.set(event as usize);
        }
        // SAFETY: a handler that only touches statics.
        if unsafe { SetConsoleCtrlHandler(Some(console_control), 1) } == 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(ShutdownRequests)
    }

    pub fn wait(&self, timeout: Duration) -> Option<String> {
        use windows_sys::Win32::System::Console::{
            CTRL_BREAK_EVENT, CTRL_CLOSE_EVENT, CTRL_C_EVENT, CTRL_LOGOFF_EVENT,
            CTRL_SHUTDOWN_EVENT,
        };
        let event = *SHUTDOWN_EVENT.get()? as HANDLE;
        let ms = timeout.as_millis().min(INFINITE as u128 - 1) as u32;
        // SAFETY: the process-lifetime event.
        if unsafe { WaitForSingleObject(event, ms) } != WAIT_OBJECT_0 {
            return None;
        }
        Some(
            match SHUTDOWN_KIND.load(Ordering::Acquire) {
                CTRL_C_EVENT => "Ctrl+C",
                CTRL_BREAK_EVENT => "Ctrl+Break",
                CTRL_CLOSE_EVENT => "console closed",
                CTRL_LOGOFF_EVENT => "logoff",
                CTRL_SHUTDOWN_EVENT => "system shutdown",
                _ => "console control event",
            }
            .to_string(),
        )
    }
}

impl Drop for ShutdownRequests {
    fn drop(&mut self) {
        use windows_sys::Win32::System::Console::SetConsoleCtrlHandler;
        // SAFETY: removes the handler `take` added.
        unsafe { SetConsoleCtrlHandler(Some(console_control), 0) };
    }
}

/// Ctrl+Break, as the console would deliver it (to the handler directly: a real console event
/// would reach the test runner too).
#[cfg(test)]
pub fn request_shutdown() {
    use windows_sys::Win32::System::Console::CTRL_BREAK_EVENT;
    // SAFETY: the handler only touches statics.
    unsafe { console_control(CTRL_BREAK_EVENT) };
}

/// The far end of a fake HID device: a message-mode pipe delivers one message per read, as the
/// HID class driver delivers one report.
#[cfg(test)]
pub struct FakeHidSender(Handle);

#[cfg(test)]
pub fn fake_hid() -> (HidDevice, FakeHidSender) {
    use std::sync::atomic::AtomicUsize;
    use windows_sys::Win32::Storage::FileSystem::{FILE_WRITE_ATTRIBUTES, PIPE_ACCESS_OUTBOUND};
    use windows_sys::Win32::System::Pipes::{
        SetNamedPipeHandleState, PIPE_READMODE_MESSAGE, PIPE_TYPE_MESSAGE,
    };
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let name = wide(&format!(
        r"\\.\pipe\cv1t-fake-hid-{}-{}",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    // SAFETY: Win32 calls with a NUL-terminated name; the handles are owned below.
    unsafe {
        let server = CreateNamedPipeW(
            name.as_ptr(),
            PIPE_ACCESS_OUTBOUND,
            PIPE_TYPE_MESSAGE | PIPE_WAIT,
            1,
            4096,
            4096,
            0,
            std::ptr::null(),
        );
        assert!(
            server != INVALID_HANDLE_VALUE,
            "{}",
            io::Error::last_os_error()
        );
        let server = Handle(server);
        let client = CreateFileW(
            name.as_ptr(),
            GENERIC_READ | FILE_WRITE_ATTRIBUTES,
            0,
            std::ptr::null(),
            OPEN_EXISTING,
            FILE_FLAG_OVERLAPPED,
            std::ptr::null_mut(),
        );
        assert!(
            client != INVALID_HANDLE_VALUE,
            "{}",
            io::Error::last_os_error()
        );
        let client = Handle(client);
        let mode = PIPE_READMODE_MESSAGE;
        assert!(
            SetNamedPipeHandleState(client.0, &mode, std::ptr::null(), std::ptr::null()) != 0,
            "{}",
            io::Error::last_os_error()
        );
        if ConnectNamedPipe(server.0, std::ptr::null_mut()) == 0 {
            assert_eq!(GetLastError(), ERROR_PIPE_CONNECTED);
        }
        (
            HidDevice::from_handle(client, 64).unwrap(),
            FakeHidSender(server),
        )
    }
}

#[cfg(test)]
pub fn fake_hid_send(sender: &mut FakeHidSender, report: &[u8]) {
    let mut wrote = 0;
    // SAFETY: our pipe handle and a buffer of the stated length.
    let ok = unsafe {
        WriteFile(
            sender.0 .0,
            report.as_ptr(),
            report.len() as u32,
            &mut wrote,
            std::ptr::null_mut(),
        )
    };
    assert!(ok != 0 && wrote as usize == report.len());
}

pub type ThreadId = u32;

pub fn current_thread() -> ThreadId {
    // SAFETY: no arguments.
    unsafe { windows_sys::Win32::System::Threading::GetCurrentThreadId() }
}

/// A thread handle, closed when dropped.
struct ThreadHandle(windows_sys::Win32::Foundation::HANDLE);

impl ThreadHandle {
    fn open(thread: ThreadId, access: u32) -> io::Result<ThreadHandle> {
        // SAFETY: plain call; a null handle is the error.
        let h = unsafe { windows_sys::Win32::System::Threading::OpenThread(access, 0, thread) };
        if h.is_null() {
            return Err(io::Error::last_os_error());
        }
        Ok(ThreadHandle(h))
    }
}

impl Drop for ThreadHandle {
    fn drop(&mut self) {
        // SAFETY: a handle we opened.
        unsafe { windows_sys::Win32::Foundation::CloseHandle(self.0) };
    }
}

/// A thread's description (its name), as SetThreadDescription set it.
fn thread_description(thread: ThreadId) -> Option<String> {
    use windows_sys::Win32::System::Threading::{
        GetThreadDescription, THREAD_QUERY_LIMITED_INFORMATION,
    };
    let h = ThreadHandle::open(thread, THREAD_QUERY_LIMITED_INFORMATION).ok()?;
    let mut text: windows_sys::core::PWSTR = std::ptr::null_mut();
    // SAFETY: a live handle and an output pointer; the string is ours to free.
    unsafe {
        if GetThreadDescription(h.0, &mut text) < 0 || text.is_null() {
            return None;
        }
        let len = (0..).take_while(|&i| *text.add(i) != 0).count();
        let name = String::from_utf16_lossy(std::slice::from_raw_parts(text, len));
        windows_sys::Win32::Foundation::LocalFree(text.cast());
        Some(name)
    }
}

pub fn thread_named(name: &str) -> Option<ThreadId> {
    use windows_sys::Win32::Foundation::{CloseHandle, INVALID_HANDLE_VALUE};
    use windows_sys::Win32::System::Diagnostics::ToolHelp::{
        CreateToolhelp32Snapshot, Thread32First, Thread32Next, TH32CS_SNAPTHREAD, THREADENTRY32,
    };
    // SAFETY: a snapshot of all threads, walked with a correctly sized entry and closed after.
    unsafe {
        let snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPTHREAD, 0);
        if snapshot == INVALID_HANDLE_VALUE {
            return None;
        }
        let process = std::process::id();
        let mut entry: THREADENTRY32 = std::mem::zeroed();
        entry.dwSize = std::mem::size_of::<THREADENTRY32>() as u32;
        let mut found = None;
        let mut more = Thread32First(snapshot, &mut entry) != 0;
        while more && found.is_none() {
            if entry.th32OwnerProcessID == process
                && thread_description(entry.th32ThreadID).as_deref() == Some(name)
            {
                found = Some(entry.th32ThreadID);
            }
            more = Thread32Next(snapshot, &mut entry) != 0;
        }
        CloseHandle(snapshot);
        found
    }
}

pub fn without_window(command: &mut std::process::Command) {
    use std::os::windows::process::CommandExt;
    use windows_sys::Win32::System::Threading::CREATE_NO_WINDOW;
    command.creation_flags(CREATE_NO_WINDOW);
}

pub fn process_running(name: &str) -> io::Result<bool> {
    use windows_sys::Win32::Foundation::{CloseHandle, INVALID_HANDLE_VALUE};
    use windows_sys::Win32::System::Diagnostics::ToolHelp::{
        CreateToolhelp32Snapshot, Process32FirstW, Process32NextW, PROCESSENTRY32W,
        TH32CS_SNAPPROCESS,
    };
    let exe = format!("{name}.exe").to_lowercase();
    // SAFETY: a snapshot of all processes, walked with a correctly sized entry and closed after.
    unsafe {
        let snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
        if snapshot == INVALID_HANDLE_VALUE {
            return Err(io::Error::last_os_error());
        }
        let mut entry: PROCESSENTRY32W = std::mem::zeroed();
        entry.dwSize = std::mem::size_of::<PROCESSENTRY32W>() as u32;
        let mut found = false;
        let mut more = Process32FirstW(snapshot, &mut entry) != 0;
        while more && !found {
            let file = &entry.szExeFile;
            let len = file.iter().position(|&c| c == 0).unwrap_or(file.len());
            found = String::from_utf16_lossy(&file[..len]).to_lowercase() == exe;
            more = Process32NextW(snapshot, &mut entry) != 0;
        }
        CloseHandle(snapshot);
        Ok(found)
    }
}

pub fn end_with_this_process(_command: &mut std::process::Command) -> io::Result<()> {
    use windows_sys::Win32::System::JobObjects::{
        AssignProcessToJobObject, CreateJobObjectW, JobObjectExtendedLimitInformation,
        SetInformationJobObject, JOBOBJECT_EXTENDED_LIMIT_INFORMATION,
        JOB_OBJECT_LIMIT_DIE_ON_UNHANDLED_EXCEPTION, JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE,
    };
    use windows_sys::Win32::System::Threading::GetCurrentProcess;
    // the job's handle stays open, never closed, until this process ends; children inherit the
    // job (Windows 8 and later nest jobs, so a job this process already runs in is no obstacle)
    static JOB: OnceLock<Result<(), i32>> = OnceLock::new();
    let joined = JOB.get_or_init(|| {
        // SAFETY: a new unnamed job, given a correctly sized limit structure, then this process.
        unsafe {
            let job = CreateJobObjectW(std::ptr::null(), std::ptr::null());
            if job.is_null() {
                return Err(io::Error::last_os_error().raw_os_error().unwrap_or(0));
            }
            let mut limits: JOBOBJECT_EXTENDED_LIMIT_INFORMATION = std::mem::zeroed();
            limits.BasicLimitInformation.LimitFlags =
                JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE | JOB_OBJECT_LIMIT_DIE_ON_UNHANDLED_EXCEPTION;
            let ok = SetInformationJobObject(
                job,
                JobObjectExtendedLimitInformation,
                (&limits as *const JOBOBJECT_EXTENDED_LIMIT_INFORMATION).cast(),
                std::mem::size_of::<JOBOBJECT_EXTENDED_LIMIT_INFORMATION>() as u32,
            ) != 0
                && AssignProcessToJobObject(job, GetCurrentProcess()) != 0;
            if !ok {
                let e = io::Error::last_os_error().raw_os_error().unwrap_or(0);
                CloseHandle(job);
                return Err(e);
            }
            Ok(())
        }
    });
    joined.map_err(io::Error::from_raw_os_error)
}

pub fn play_wav(wav: &[u8]) {
    use windows_sys::Win32::Media::Audio::{PlaySoundW, SND_MEMORY, SND_NODEFAULT, SND_SYNC};
    // SAFETY: with SND_MEMORY the "name" is the WAV image, read until the sound ends (SND_SYNC).
    unsafe {
        PlaySoundW(
            wav.as_ptr().cast(),
            std::ptr::null_mut(),
            SND_MEMORY | SND_SYNC | SND_NODEFAULT,
        )
    };
}

/// A string property of a device, as SetupAPI keeps it.
///
/// # Safety
/// `set` and `data` must name a device of a live device information set.
unsafe fn device_property(
    set: windows_sys::Win32::Devices::DeviceAndDriverInstallation::HDEVINFO,
    data: &windows_sys::Win32::Devices::DeviceAndDriverInstallation::SP_DEVINFO_DATA,
    property: u32,
) -> Option<String> {
    use windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupDiGetDeviceRegistryPropertyW;
    let mut buf = [0u16; 512];
    let mut size = 0;
    // SAFETY: as the caller promises; a buffer of the stated size in bytes.
    let ok = unsafe {
        SetupDiGetDeviceRegistryPropertyW(
            set,
            data,
            property,
            std::ptr::null_mut(),
            buf.as_mut_ptr().cast(),
            std::mem::size_of_val(&buf) as u32,
            &mut size,
        )
    };
    if ok == 0 {
        return None;
    }
    let len = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
    Some(String::from_utf16_lossy(&buf[..len])).filter(|s| !s.is_empty())
}

/// The present devices of `vendor`, of every class; with `enumerator` (such as `"USB"`), only
/// those that bus enumerated, so a frequent scan does not list every device on the system.
fn usb_devices_each(
    vendor: u16,
    enumerator: Option<&str>,
    mut visit: impl FnMut(u32, Option<u32>, crate::platform::usb::Node),
) -> io::Result<()> {
    use crate::platform::usb::Node;
    use windows_sys::Win32::Devices::DeviceAndDriverInstallation::{
        CM_Get_DevNode_Status, CM_Get_Device_IDW, CM_Get_Parent, SetupDiEnumDeviceInfo,
        SetupDiGetDeviceInstanceIdW, CR_SUCCESS, DIGCF_ALLCLASSES, DN_HAS_PROBLEM,
        SPDRP_DEVICEDESC, SPDRP_FRIENDLYNAME, SPDRP_SERVICE, SP_DEVINFO_DATA,
    };
    use windows_sys::Win32::Foundation::ERROR_NO_MORE_ITEMS;
    let enumerator = enumerator.map(wide);
    // SAFETY: SetupAPI calls with valid out-pointers, a NUL-terminated enumerator name or null,
    // and correctly sized structures; the device information set is destroyed once.
    unsafe {
        let set = SetupDiGetClassDevsW(
            std::ptr::null(),
            enumerator.as_ref().map_or(std::ptr::null(), |e| e.as_ptr()),
            std::ptr::null_mut(),
            DIGCF_ALLCLASSES | DIGCF_PRESENT,
        );
        if set == INVALID_HANDLE_VALUE as isize {
            return Err(io::Error::last_os_error());
        }
        let result = (|| -> io::Result<()> {
            for index in 0.. {
                let mut data: SP_DEVINFO_DATA = std::mem::zeroed();
                data.cbSize = std::mem::size_of::<SP_DEVINFO_DATA>() as u32;
                if SetupDiEnumDeviceInfo(set, index, &mut data) == 0 {
                    let error = io::Error::last_os_error();
                    if error.raw_os_error() == Some(ERROR_NO_MORE_ITEMS as i32) {
                        break;
                    }
                    return Err(error);
                }
                let mut id = [0u16; 512];
                let identity = if SetupDiGetDeviceInstanceIdW(
                    set,
                    &data,
                    id.as_mut_ptr(),
                    id.len() as u32,
                    std::ptr::null_mut(),
                ) == 0
                {
                    Err(io::Error::last_os_error())
                } else {
                    let len = id.iter().position(|&c| c == 0).unwrap_or(id.len());
                    Ok(String::from_utf16_lossy(&id[..len]))
                };
                let Some((id, product)) = crate::platform::usb::instance(vendor, identity)? else {
                    continue;
                };
                let (mut status, mut problem) = (0, 0);
                let status = (CM_Get_DevNode_Status(&mut status, &mut problem, data.DevInst, 0)
                    == CR_SUCCESS)
                    .then_some(status);
                let problem = status
                    .is_some_and(|s| s & DN_HAS_PROBLEM != 0)
                    .then_some(problem);
                let mut parent_node = 0;
                let mut parent = [0u16; 512];
                let parent = (CM_Get_Parent(&mut parent_node, data.DevInst, 0) == CR_SUCCESS
                    && CM_Get_Device_IDW(parent_node, parent.as_mut_ptr(), parent.len() as u32, 0)
                        == CR_SUCCESS)
                    .then(|| {
                        let len = parent.iter().position(|&c| c == 0).unwrap_or(parent.len());
                        String::from_utf16_lossy(&parent[..len])
                    });
                visit(
                    data.DevInst,
                    status,
                    Node {
                        id,
                        product,
                        name: device_property(set, &data, SPDRP_FRIENDLYNAME)
                            .or_else(|| device_property(set, &data, SPDRP_DEVICEDESC))
                            .unwrap_or_default(),
                        driver: device_property(set, &data, SPDRP_SERVICE),
                        problem,
                        parent,
                    },
                );
            }
            Ok(())
        })();
        SetupDiDestroyDeviceInfoList(set);
        result
    }
}

pub fn usb_devices(vendor: u16) -> io::Result<Vec<crate::platform::usb::Node>> {
    let mut nodes = Vec::new();
    usb_devices_each(vendor, None, |_, _, node| nodes.push(node))?;
    nodes.sort_by(|a, b| a.id.cmp(&b.id));
    Ok(nodes)
}

fn sensor_arrival(devinst: u32) -> Option<u64> {
    use windows_sys::Win32::Devices::{
        DeviceAndDriverInstallation::{CM_Get_DevNode_PropertyW, CR_SUCCESS},
        Properties::{DEVPKEY_Device_LastArrivalDate, DEVPROP_TYPE_FILETIME},
    };
    let (mut arrival, mut kind, mut size) = (0u64, 0u32, 8u32);
    // SAFETY: the property is a FILETIME; the output buffer has the stated eight bytes.
    let result = unsafe {
        CM_Get_DevNode_PropertyW(
            devinst,
            &DEVPKEY_Device_LastArrivalDate,
            &mut kind,
            (&mut arrival as *mut u64).cast(),
            &mut size,
            0,
        )
    };
    (result == CR_SUCCESS && kind == DEVPROP_TYPE_FILETIME && size == 8).then_some(arrival)
}

fn sensor_interface_present(id: &[u16], guid: u128) -> bool {
    use windows_sys::Win32::Devices::DeviceAndDriverInstallation::{
        CM_Get_Device_Interface_ListW, CM_Get_Device_Interface_List_SizeW,
        CM_GET_DEVICE_INTERFACE_LIST_PRESENT, CR_SUCCESS,
    };
    let guid = windows_sys::core::GUID::from_u128(guid);
    let mut size = 0;
    // SAFETY: the instance ID is NUL-terminated and the output size pointer is valid.
    if unsafe {
        CM_Get_Device_Interface_List_SizeW(
            &mut size,
            &guid,
            id.as_ptr(),
            CM_GET_DEVICE_INTERFACE_LIST_PRESENT,
        )
    } != CR_SUCCESS
        || size <= 1
    {
        return false;
    }
    let mut paths = vec![0u16; size as usize];
    // SAFETY: paths holds the number of UTF-16 characters reported by the size query.
    // A registration changing between calls is unready; the next scan tries again.
    unsafe {
        CM_Get_Device_Interface_ListW(
            &guid,
            id.as_ptr(),
            paths.as_mut_ptr(),
            size,
            CM_GET_DEVICE_INTERFACE_LIST_PRESENT,
        ) == CR_SUCCESS
            && paths[0] != 0
    }
}

pub fn winusb_interface_active(id: &str, whole_device: bool) -> bool {
    sensor_interface(id, whole_device)
}

fn sensor_interface(id: &str, whole_device: bool) -> bool {
    if whole_device {
        let id = wide(id);
        return crate::platform::usb::winusb_interface_ready(true, &[], |guid| {
            sensor_interface_present(&id, guid)
        });
    }
    use windows_sys::Win32::{
        Foundation::{ERROR_FILE_NOT_FOUND, ERROR_SUCCESS},
        System::Registry::{RegCloseKey, RegQueryValueExW, REG_MULTI_SZ, REG_SZ},
    };
    let Ok(node) = DeviceNode::open(id) else {
        return false;
    };
    let Ok(key) = node.key(false) else {
        return false;
    };
    // SAFETY: this read-only key is open, value names are terminated and the byte buffer
    // covers the size query. A resize or failed query is unready until the next scan.
    let registered = unsafe {
        (|| {
            let mut name = wide("DeviceInterfaceGUIDs");
            let (mut size, mut kind) = (0u32, 0u32);
            let mut result = RegQueryValueExW(
                key,
                name.as_ptr(),
                std::ptr::null(),
                &mut kind,
                std::ptr::null_mut(),
                &mut size,
            );
            if result == ERROR_FILE_NOT_FOUND {
                name = wide("DeviceInterfaceGUID");
                result = RegQueryValueExW(
                    key,
                    name.as_ptr(),
                    std::ptr::null(),
                    &mut kind,
                    std::ptr::null_mut(),
                    &mut size,
                );
            }
            if result != ERROR_SUCCESS || !matches!(kind, REG_SZ | REG_MULTI_SZ) || size % 2 != 0 {
                return None;
            }
            let mut data = vec![0u16; size as usize / 2 + 2];
            let result = RegQueryValueExW(
                key,
                name.as_ptr(),
                std::ptr::null(),
                &mut kind,
                data.as_mut_ptr().cast(),
                &mut size,
            );
            if result != ERROR_SUCCESS || !matches!(kind, REG_SZ | REG_MULTI_SZ) || size % 2 != 0 {
                return None;
            }
            data.truncate(size as usize / 2);
            Some(data)
        })()
    };
    // SAFETY: this function owns the key and closes it once, after every read outcome.
    unsafe {
        RegCloseKey(key);
    }
    let Some(registered) = registered else {
        return false;
    };
    let id = wide(id);
    crate::platform::usb::winusb_interface_ready(false, &registered, |guid| {
        sensor_interface_present(&id, guid)
    })
}

fn sensor_grouped_function(devinst: u32, id: &str) -> bool {
    use windows_sys::Win32::Devices::{
        DeviceAndDriverInstallation::{CM_Get_DevNode_PropertyW, CR_SUCCESS},
        Properties::{DEVPKEY_Device_CompatibleIds, DEVPROP_TYPE_STRING_LIST},
    };
    let mut ids = [0u16; 512];
    let (mut kind, mut size) = (0, std::mem::size_of_val(&ids) as u32);
    // SAFETY: a live node's read-only string-list property and a buffer of the stated size.
    let result = unsafe {
        CM_Get_DevNode_PropertyW(
            devinst,
            &DEVPKEY_Device_CompatibleIds,
            &mut kind,
            ids.as_mut_ptr().cast(),
            &mut size,
            0,
        )
    };
    result == CR_SUCCESS
        && kind == DEVPROP_TYPE_STRING_LIST
        && size % 2 == 0
        && (size as usize) <= std::mem::size_of_val(&ids)
        && crate::platform::usb::cv1_grouped_function(id, &ids[..size as usize / 2])
}

pub fn usb_sensors() -> io::Result<Vec<crate::platform::usb::Sensor>> {
    use crate::platform::usb::WindowsSensorNode;
    use windows_sys::Win32::Devices::DeviceAndDriverInstallation::DN_STARTED;
    let mut nodes = Vec::new();
    // every second: the USB bus's own devices only, the sensors and their interfaces among them
    usb_devices_each(0x2833, Some("USB"), |devinst, status, node| {
        let upper = node.id.to_ascii_uppercase();
        if node.product != 0x0211 || !upper.starts_with(r"USB\VID_2833&PID_0211") {
            return;
        }
        let root = upper.starts_with(r"USB\VID_2833&PID_0211\");
        let winusb = node
            .driver
            .as_deref()
            .is_some_and(|s| s.eq_ignore_ascii_case("winusb"));
        nodes.push(WindowsSensorNode {
            arrival: root.then(|| sensor_arrival(devinst)).flatten(),
            started: status.map(|s| s & DN_STARTED != 0),
            interface: winusb && sensor_interface(&node.id, root),
            grouped: !root && sensor_grouped_function(devinst, &node.id),
            node,
        });
    })?;
    Ok(crate::platform::usb::sensors_on_windows(&nodes))
}

/// A string or number under HKEY_LOCAL_MACHINE.
fn machine_value(key: &str, value: &str) -> Option<String> {
    use windows_sys::Win32::System::Registry::{
        RegGetValueW, HKEY_LOCAL_MACHINE, REG_DWORD, RRF_RT_REG_DWORD, RRF_RT_REG_SZ,
    };
    let (key, value) = (wide(key), wide(value));
    let mut buf = [0u16; 256];
    let mut size = std::mem::size_of_val(&buf) as u32;
    let mut kind = 0;
    // SAFETY: NUL-terminated names and a buffer of the stated size in bytes.
    let status = unsafe {
        RegGetValueW(
            HKEY_LOCAL_MACHINE,
            key.as_ptr(),
            value.as_ptr(),
            RRF_RT_REG_SZ | RRF_RT_REG_DWORD,
            &mut kind,
            buf.as_mut_ptr().cast(),
            &mut size,
        )
    };
    if status != 0 {
        return None;
    }
    if kind == REG_DWORD {
        return Some((u32::from(buf[0]) | (u32::from(buf[1]) << 16)).to_string());
    }
    let len = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
    Some(String::from_utf16_lossy(&buf[..len]))
}

pub fn system_description() -> String {
    let key = r"SOFTWARE\Microsoft\Windows NT\CurrentVersion";
    let build = machine_value(key, "CurrentBuild").unwrap_or_default();
    let update = machine_value(key, "UBR").unwrap_or_default();
    // DisplayVersion ("24H2") since 20H2, ReleaseId ("2004") before
    let feature = machine_value(key, "DisplayVersion")
        .or_else(|| machine_value(key, "ReleaseId"))
        .unwrap_or_default();
    // Windows 11 still names itself Windows 10 in ProductName; its builds start at 22000
    let generation = if build.parse::<u32>().is_ok_and(|b| b >= 22_000) {
        "11"
    } else {
        "10"
    };
    let edition = machine_value(key, "EditionID").unwrap_or_default();
    let name = [format!("Windows {generation}"), edition, feature]
        .into_iter()
        .filter(|part| !part.is_empty())
        .collect::<Vec<_>>()
        .join(" ");
    format!("{name} (build {build}.{update})")
}

pub fn desktop() -> Option<std::path::PathBuf> {
    use std::os::windows::ffi::OsStringExt;
    use windows_sys::Win32::System::Com::CoTaskMemFree;
    use windows_sys::Win32::UI::Shell::{FOLDERID_Desktop, SHGetKnownFolderPath};
    let mut path = std::ptr::null_mut();
    // SAFETY: the known folder's ID and an out-pointer; the string is freed once.
    unsafe {
        let found =
            SHGetKnownFolderPath(&FOLDERID_Desktop, 0, std::ptr::null_mut(), &mut path) >= 0;
        let result = found.then(|| {
            let mut len = 0;
            while *path.add(len) != 0 {
                len += 1;
            }
            std::path::PathBuf::from(std::ffi::OsString::from_wide(std::slice::from_raw_parts(
                path, len,
            )))
        });
        CoTaskMemFree(path.cast());
        result
    }
}

pub fn show_file(path: &Path) -> bool {
    use std::os::windows::process::CommandExt;
    // Explorer takes "/select," and the path as one argument, the path in quotes
    std::process::Command::new("explorer")
        .raw_arg(format!("/select,\"{}\"", path.display()))
        .spawn()
        .is_ok()
}

pub fn alert(title: &str, text: &str) {
    use windows_sys::Win32::UI::WindowsAndMessaging::{MessageBoxW, MB_ICONERROR, MB_OK};
    let (title, text) = (wide(title), wide(text));
    // SAFETY: NUL-terminated strings that outlive the call; no owner window.
    unsafe {
        MessageBoxW(
            std::ptr::null_mut(),
            text.as_ptr(),
            title.as_ptr(),
            MB_OK | MB_ICONERROR,
        )
    };
}

/// A device node, opened alone in a device information set of its own.
struct DeviceNode {
    set: windows_sys::Win32::Devices::DeviceAndDriverInstallation::HDEVINFO,
    data: windows_sys::Win32::Devices::DeviceAndDriverInstallation::SP_DEVINFO_DATA,
}

impl DeviceNode {
    fn open(id: &str) -> io::Result<DeviceNode> {
        use windows_sys::Win32::Devices::DeviceAndDriverInstallation::{
            SetupDiCreateDeviceInfoList, SetupDiOpenDeviceInfoW, SP_DEVINFO_DATA,
        };
        // SAFETY: an empty set, then the node by its instance ID into it; the set is destroyed
        // with the DeviceNode.
        unsafe {
            let set = SetupDiCreateDeviceInfoList(std::ptr::null(), std::ptr::null_mut());
            if set == INVALID_HANDLE_VALUE as isize {
                return Err(io::Error::last_os_error());
            }
            let mut node = DeviceNode {
                set,
                data: std::mem::zeroed(),
            };
            node.data.cbSize = std::mem::size_of::<SP_DEVINFO_DATA>() as u32;
            let id = wide(id);
            if SetupDiOpenDeviceInfoW(set, id.as_ptr(), std::ptr::null_mut(), 0, &mut node.data)
                == 0
            {
                return Err(io::Error::last_os_error());
            }
            Ok(node)
        }
    }

    /// The node's own registry key (its "Device Parameters"), opened or created.
    fn key(&self, create: bool) -> io::Result<windows_sys::Win32::System::Registry::HKEY> {
        use windows_sys::Win32::Devices::DeviceAndDriverInstallation::{
            SetupDiCreateDevRegKeyW, SetupDiOpenDevRegKey, DICS_FLAG_GLOBAL, DIREG_DEV,
        };
        use windows_sys::Win32::System::Registry::KEY_READ;
        // SAFETY: the node of a live set; the key is closed by the caller.
        let key = unsafe {
            if create {
                SetupDiCreateDevRegKeyW(
                    self.set,
                    &self.data,
                    DICS_FLAG_GLOBAL,
                    0,
                    DIREG_DEV,
                    std::ptr::null_mut(),
                    std::ptr::null(),
                )
            } else {
                SetupDiOpenDevRegKey(
                    self.set,
                    &self.data,
                    DICS_FLAG_GLOBAL,
                    0,
                    DIREG_DEV,
                    KEY_READ,
                )
            }
        };
        if key == INVALID_HANDLE_VALUE {
            return Err(io::Error::last_os_error());
        }
        Ok(key)
    }
}

impl Drop for DeviceNode {
    fn drop(&mut self) {
        use windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupDiDestroyDeviceInfoList;
        // SAFETY: the set this node owns, destroyed once.
        unsafe { SetupDiDestroyDeviceInfoList(self.set) };
    }
}

/// The class of winusb.inf's devices, USBDevice.
const USB_DEVICE_CLASS: &str = "{88BAE032-5A81-49F0-BC3D-A4FF138216D6}";
/// The generic "WinUsb Device" in winusb.inf, by the compatible ID it lists it under.
const WINUSB_GENERIC: &str = "USB\\MS_COMP_WINUSB";

pub fn use_winusb(id: &str) -> io::Result<bool> {
    use crate::platform::usb::WINUSB_INTERFACE;
    use std::os::windows::ffi::OsStrExt;
    use windows_sys::Win32::Devices::DeviceAndDriverInstallation::{
        DiInstallDevice, SetupDiBuildDriverInfoList, SetupDiEnumDriverInfoW,
        SetupDiGetDeviceInstallParamsW, SetupDiGetDriverInfoDetailW,
        SetupDiSetDeviceInstallParamsW, SetupDiSetDeviceRegistryPropertyW,
        SetupDiSetSelectedDriverW, DI_ENUMSINGLEINF, DI_FLAGSEX_ALLOWEXCLUDEDDRVS,
        SPDIT_CLASSDRIVER, SPDRP_CLASSGUID, SP_DEVINSTALL_PARAMS_W, SP_DRVINFO_DATA_V2_W,
        SP_DRVINFO_DETAIL_DATA_W,
    };
    use windows_sys::Win32::System::Registry::{RegCloseKey, RegSetValueExW, REG_MULTI_SZ};
    let mut node = DeviceNode::open(id)?;
    // SAFETY: SetupAPI and registry calls on the node of a live set, with correctly sized
    // structures and buffers; the registry key is closed once.
    unsafe {
        // the device interface WinUSB offers the node under, for libusb to find it by
        let key = node.key(true)?;
        let guids: Vec<u16> = WINUSB_INTERFACE.encode_utf16().chain([0, 0]).collect();
        let status = RegSetValueExW(
            key,
            wide("DeviceInterfaceGUIDs").as_ptr(),
            0,
            REG_MULTI_SZ,
            guids.as_ptr().cast(),
            (guids.len() * 2) as u32,
        );
        RegCloseKey(key);
        if status != 0 {
            return Err(io::Error::from_raw_os_error(status as i32));
        }
        // winusb.inf's class, so its drivers are the node's class drivers
        let class = wide(USB_DEVICE_CLASS);
        if SetupDiSetDeviceRegistryPropertyW(
            node.set,
            &mut node.data,
            SPDRP_CLASSGUID,
            class.as_ptr().cast(),
            (class.len() * 2) as u32,
        ) == 0
        {
            return Err(io::Error::last_os_error());
        }
        // the drivers of winusb.inf alone, those that do not list the node's IDs included
        let mut params: SP_DEVINSTALL_PARAMS_W = std::mem::zeroed();
        params.cbSize = std::mem::size_of::<SP_DEVINSTALL_PARAMS_W>() as u32;
        if SetupDiGetDeviceInstallParamsW(node.set, &node.data, &mut params) == 0 {
            return Err(io::Error::last_os_error());
        }
        let windows = std::env::var_os("SystemRoot").unwrap_or_else(|| r"C:\Windows".into());
        let inf = std::path::Path::new(&windows).join(r"INF\winusb.inf");
        let inf: Vec<u16> = inf.as_os_str().encode_wide().chain([0]).collect();
        if inf.len() > params.DriverPath.len() {
            return Err(io::Error::other("the Windows directory's path is too long"));
        }
        params.DriverPath[..inf.len()].copy_from_slice(&inf);
        params.Flags |= DI_ENUMSINGLEINF;
        params.FlagsEx |= DI_FLAGSEX_ALLOWEXCLUDEDDRVS;
        if SetupDiSetDeviceInstallParamsW(node.set, &node.data, &params) == 0
            || SetupDiBuildDriverInfoList(node.set, &mut node.data, SPDIT_CLASSDRIVER) == 0
        {
            return Err(io::Error::last_os_error());
        }
        let mut chosen = None;
        for index in 0.. {
            let mut driver: SP_DRVINFO_DATA_V2_W = std::mem::zeroed();
            driver.cbSize = std::mem::size_of::<SP_DRVINFO_DATA_V2_W>() as u32;
            if SetupDiEnumDriverInfoW(node.set, &node.data, SPDIT_CLASSDRIVER, index, &mut driver)
                == 0
            {
                break;
            }
            // the details end in the hardware IDs; 4 KB holds winusb.inf's
            let mut storage = vec![0u64; 512];
            let detail = storage.as_mut_ptr() as *mut SP_DRVINFO_DETAIL_DATA_W;
            (*detail).cbSize = std::mem::size_of::<SP_DRVINFO_DETAIL_DATA_W>() as u32;
            if SetupDiGetDriverInfoDetailW(
                node.set,
                &node.data,
                &driver,
                detail,
                (storage.len() * 8) as u32,
                std::ptr::null_mut(),
            ) == 0
            {
                continue;
            }
            let ids = std::ptr::addr_of!((*detail).HardwareID) as *const u16;
            let mut len = 0;
            while *ids.add(len) != 0 {
                len += 1;
            }
            let id = String::from_utf16_lossy(std::slice::from_raw_parts(ids, len));
            if id.eq_ignore_ascii_case(WINUSB_GENERIC) {
                chosen = Some(driver);
                break;
            }
        }
        let mut driver = chosen.ok_or_else(|| {
            io::Error::new(io::ErrorKind::NotFound, "winusb.inf has no WinUsb Device")
        })?;
        if SetupDiSetSelectedDriverW(node.set, &mut node.data, &mut driver) == 0 {
            return Err(io::Error::last_os_error());
        }
        let mut reboot = 0;
        if DiInstallDevice(
            std::ptr::null_mut(),
            node.set,
            &node.data,
            &driver,
            0,
            &mut reboot,
        ) == 0
        {
            return Err(io::Error::last_os_error());
        }
        Ok(reboot != 0)
    }
}

pub fn set_up_by_us(id: &str) -> bool {
    use crate::platform::usb::WINUSB_INTERFACE;
    use windows_sys::Win32::System::Registry::{RegCloseKey, RegQueryValueExW};
    let Ok(node) = DeviceNode::open(id) else {
        return false;
    };
    let Ok(key) = node.key(false) else {
        return false;
    };
    let mut buf = [0u16; 128];
    let mut size = std::mem::size_of_val(&buf) as u32;
    // SAFETY: an open key and a buffer of the stated size in bytes; the key is closed once.
    let status = unsafe {
        let status = RegQueryValueExW(
            key,
            wide("DeviceInterfaceGUIDs").as_ptr(),
            std::ptr::null(),
            std::ptr::null_mut(),
            buf.as_mut_ptr().cast(),
            &mut size,
        );
        RegCloseKey(key);
        status
    };
    let len = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
    status == 0 && String::from_utf16_lossy(&buf[..len]).eq_ignore_ascii_case(WINUSB_INTERFACE)
}

pub fn remove_driver(id: &str) -> io::Result<bool> {
    use windows_sys::Win32::Devices::DeviceAndDriverInstallation::{
        CM_Locate_DevNodeW, CM_Reenumerate_DevNode, DiUninstallDevice, CM_LOCATE_DEVNODE_NORMAL,
        CM_REENUMERATE_SYNCHRONOUS, CR_SUCCESS,
    };
    let node = DeviceNode::open(id)?;
    // SAFETY: the node of a live set; then the device tree's root, looked up and rescanned.
    unsafe {
        let mut reboot = 0;
        if DiUninstallDevice(std::ptr::null_mut(), node.set, &node.data, 0, &mut reboot) == 0 {
            return Err(io::Error::last_os_error());
        }
        let mut root = 0;
        if CM_Locate_DevNodeW(&mut root, std::ptr::null(), CM_LOCATE_DEVNODE_NORMAL) != CR_SUCCESS
            || CM_Reenumerate_DevNode(root, CM_REENUMERATE_SYNCHRONOUS) != CR_SUCCESS
        {
            return Err(io::Error::other(
                "Windows did not look for the device again: unplug it and plug it back in",
            ));
        }
        Ok(reboot != 0)
    }
}

pub fn can_open(_id: &str) -> io::Result<()> {
    Err(io::Error::new(
        io::ErrorKind::Unsupported,
        "on Windows the driver a device runs with says whether it can be opened",
    ))
}

pub fn elevated() -> bool {
    use windows_sys::Win32::Security::{
        GetTokenInformation, TokenElevation, TOKEN_ELEVATION, TOKEN_QUERY,
    };
    use windows_sys::Win32::System::Threading::{GetCurrentProcess, OpenProcessToken};
    // SAFETY: this process's token, queried with a correctly sized structure and closed once.
    unsafe {
        let mut token = std::ptr::null_mut();
        if OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &mut token) == 0 {
            return false;
        }
        let mut elevation: TOKEN_ELEVATION = std::mem::zeroed();
        let mut size = 0;
        let ok = GetTokenInformation(
            token,
            TokenElevation,
            (&mut elevation as *mut TOKEN_ELEVATION).cast(),
            std::mem::size_of::<TOKEN_ELEVATION>() as u32,
            &mut size,
        ) != 0;
        CloseHandle(token);
        ok && elevation.TokenIsElevated != 0
    }
}

pub fn run_elevated(args: &[&str]) -> io::Result<i32> {
    use std::os::windows::ffi::OsStrExt;
    use windows_sys::Win32::System::Threading::{GetExitCodeProcess, INFINITE};
    use windows_sys::Win32::UI::Shell::{
        ShellExecuteExW, SEE_MASK_NOASYNC, SEE_MASK_NOCLOSEPROCESS, SHELLEXECUTEINFOW,
    };
    const SW_SHOWNORMAL: i32 = 1;
    const ERROR_CANCELLED: i32 = 1223;
    let exe: Vec<u16> = std::env::current_exe()?
        .as_os_str()
        .encode_wide()
        .chain([0])
        .collect();
    let (verb, parameters) = (wide("runas"), wide(&args.join(" ")));
    // SAFETY: a correctly sized structure of NUL-terminated strings that outlive the call; the
    // process handle it returns is waited on and closed once.
    unsafe {
        let mut info: SHELLEXECUTEINFOW = std::mem::zeroed();
        info.cbSize = std::mem::size_of::<SHELLEXECUTEINFOW>() as u32;
        info.fMask = SEE_MASK_NOCLOSEPROCESS | SEE_MASK_NOASYNC;
        info.lpVerb = verb.as_ptr();
        info.lpFile = exe.as_ptr();
        info.lpParameters = parameters.as_ptr();
        info.nShow = SW_SHOWNORMAL;
        if ShellExecuteExW(&mut info) == 0 {
            let e = io::Error::last_os_error();
            return Err(if e.raw_os_error() == Some(ERROR_CANCELLED) {
                io::Error::new(io::ErrorKind::PermissionDenied, "the user said no")
            } else {
                e
            });
        }
        if info.hProcess.is_null() {
            return Err(io::Error::other("Windows started no process"));
        }
        WaitForSingleObject(info.hProcess, INFINITE);
        let mut code = 0;
        let got = GetExitCodeProcess(info.hProcess, &mut code) != 0;
        CloseHandle(info.hProcess);
        if !got {
            return Err(io::Error::last_os_error());
        }
        Ok(code as i32)
    }
}

fn make_realtime(thread: ThreadId, priority: u32) -> Result<String, String> {
    use windows_sys::Win32::System::Threading::{
        SetThreadPriority, THREAD_PRIORITY_HIGHEST, THREAD_PRIORITY_TIME_CRITICAL,
        THREAD_SET_LIMITED_INFORMATION,
    };
    let (level, what) = if priority >= 10 {
        (THREAD_PRIORITY_TIME_CRITICAL, "time-critical priority")
    } else {
        (THREAD_PRIORITY_HIGHEST, "highest priority")
    };
    let h =
        ThreadHandle::open(thread, THREAD_SET_LIMITED_INFORMATION).map_err(|e| e.to_string())?;
    // SAFETY: a live handle opened for setting information.
    if unsafe { SetThreadPriority(h.0, level) } == 0 {
        return Err(io::Error::last_os_error().to_string());
    }
    Ok(what.into())
}

pub fn make_high_priority(thread: ThreadId, nice_level: i32) -> Result<String, String> {
    if !(-20..=19).contains(&nice_level) {
        return Err(format!("invalid nice level {nice_level}"));
    }
    let priority = if nice_level <= -15 { 10 } else { 9 };
    make_realtime(thread, priority)
}

/// The thread's own affinity mask. Processor group 0 only (64 CPUs): a thread placed in another
/// group (on a machine with more) is refused.
pub fn allowed_cpus(thread: ThreadId) -> io::Result<Vec<usize>> {
    use windows_sys::Win32::System::SystemInformation::GROUP_AFFINITY;
    use windows_sys::Win32::System::Threading::{
        GetThreadGroupAffinity, THREAD_QUERY_LIMITED_INFORMATION,
    };
    let h = ThreadHandle::open(thread, THREAD_QUERY_LIMITED_INFORMATION)?;
    // SAFETY: a plain structure, all zeros a valid value.
    let mut affinity: GROUP_AFFINITY = unsafe { std::mem::zeroed() };
    // SAFETY: a live handle with query access, and a structure to fill.
    if unsafe { GetThreadGroupAffinity(h.0, &mut affinity) } == 0 {
        return Err(io::Error::last_os_error());
    }
    if affinity.Group != 0 {
        return Err(io::Error::new(
            io::ErrorKind::Unsupported,
            format!("the thread runs in processor group {}", affinity.Group),
        ));
    }
    Ok((0..usize::BITS as usize)
        .filter(|cpu| affinity.Mask & (1 << cpu) != 0)
        .collect())
}

pub fn set_cpus(thread: ThreadId, cpus: &[usize]) -> io::Result<()> {
    use windows_sys::Win32::System::Threading::{
        SetThreadAffinityMask, THREAD_QUERY_INFORMATION, THREAD_SET_INFORMATION,
    };
    let mut mask = 0usize;
    for &cpu in cpus {
        if cpu >= usize::BITS as usize {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("CPU {cpu} is outside processor group 0"),
            ));
        }
        mask |= 1 << cpu;
    }
    let h = ThreadHandle::open(thread, THREAD_SET_INFORMATION | THREAD_QUERY_INFORMATION)?;
    // SAFETY: a live handle with the access the call needs; 0 is the error.
    if unsafe { SetThreadAffinityMask(h.0, mask) } == 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

pub fn nice_level(_thread: ThreadId) -> Option<i32> {
    None
}

pub fn lock_memory() -> io::Result<bool> {
    Err(io::Error::new(
        io::ErrorKind::Unsupported,
        "Windows has no counterpart to mlockall",
    ))
}

pub fn random_u64() -> io::Result<u64> {
    use windows_sys::Win32::Security::Cryptography::{
        BCryptGenRandom, BCRYPT_USE_SYSTEM_PREFERRED_RNG,
    };
    let mut v = 0u64;
    // SAFETY: an 8-byte buffer and the system's preferred generator (no algorithm handle).
    let status = unsafe {
        BCryptGenRandom(
            std::ptr::null_mut(),
            &mut v as *mut u64 as *mut u8,
            8,
            BCRYPT_USE_SYSTEM_PREFERRED_RNG,
        )
    };
    if status < 0 {
        return Err(io::Error::other(format!(
            "BCryptGenRandom: NTSTATUS {status:#x}"
        )));
    }
    Ok(v)
}

pub fn opt_out_of_throttling() -> io::Result<()> {
    use windows_sys::Win32::System::Threading::{
        GetCurrentProcess, ProcessPowerThrottling, SetProcessInformation,
        PROCESS_POWER_THROTTLING_CURRENT_VERSION, PROCESS_POWER_THROTTLING_EXECUTION_SPEED,
        PROCESS_POWER_THROTTLING_STATE,
    };
    let state = PROCESS_POWER_THROTTLING_STATE {
        Version: PROCESS_POWER_THROTTLING_CURRENT_VERSION,
        ControlMask: PROCESS_POWER_THROTTLING_EXECUTION_SPEED,
        StateMask: 0,
    };
    // SAFETY: this process's pseudo-handle and a correctly sized state.
    let ok = unsafe {
        SetProcessInformation(
            GetCurrentProcess(),
            ProcessPowerThrottling,
            &state as *const PROCESS_POWER_THROTTLING_STATE as *const std::ffi::c_void,
            std::mem::size_of::<PROCESS_POWER_THROTTLING_STATE>() as u32,
        )
    };
    if ok == 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

pub fn append_private(path: &Path) -> io::Result<File> {
    OpenOptions::new()
        .create(true)
        .append(true)
        .custom_flags(FILE_FLAG_OPEN_REPARSE_POINT)
        .open(path)
}

pub fn console_width() -> Option<usize> {
    use windows_sys::Win32::System::Console::{
        GetConsoleScreenBufferInfo, GetStdHandle, CONSOLE_SCREEN_BUFFER_INFO, STD_OUTPUT_HANDLE,
    };
    // SAFETY: the standard output handle and a zeroed structure; the call fails when standard
    // output is not a console.
    unsafe {
        let mut info: CONSOLE_SCREEN_BUFFER_INFO = std::mem::zeroed();
        // Lines wrap at the buffer's width.
        (GetConsoleScreenBufferInfo(GetStdHandle(STD_OUTPUT_HANDLE), &mut info) != 0
            && info.dwSize.X > 0)
            .then_some(info.dwSize.X as usize)
    }
}

pub fn console_closes_with_us() -> bool {
    use windows_sys::Win32::System::Console::GetConsoleProcessList;
    let mut processes = [0u32; 2];
    // SAFETY: a buffer of the stated length; the count of processes at this console comes back,
    // 0 when there is none.
    unsafe { GetConsoleProcessList(processes.as_mut_ptr(), processes.len() as u32) == 1 }
}

pub fn flush_console_input() {
    use windows_sys::Win32::System::Console::{
        FlushConsoleInputBuffer, GetConsoleMode, GetConsoleScreenBufferInfo,
        GetNumberOfConsoleInputEvents, GetStdHandle, SetConsoleCursorPosition, WriteConsoleInputW,
        CONSOLE_SCREEN_BUFFER_INFO, INPUT_RECORD, KEY_EVENT, STD_INPUT_HANDLE, STD_OUTPUT_HANDLE,
    };
    const VK_ESCAPE: u16 = 0x1b;
    // SAFETY: the standard handles, used only when they are a console; plain records and
    // structures.
    unsafe {
        let input = GetStdHandle(STD_INPUT_HANDLE);
        let mut mode = 0;
        if GetConsoleMode(input, &mut mode) == 0 {
            return;
        }
        FlushConsoleInputBuffer(input);
        // A read waiting for Enter keeps the keys typed so far in a line of its own, which the
        // flush does not reach. Esc clears that line, as it does at a prompt.
        let key = |down| {
            let mut record: INPUT_RECORD = std::mem::zeroed();
            record.EventType = KEY_EVENT as u16;
            record.Event.KeyEvent.bKeyDown = down;
            record.Event.KeyEvent.wRepeatCount = 1;
            record.Event.KeyEvent.wVirtualKeyCode = VK_ESCAPE;
            record.Event.KeyEvent.wVirtualScanCode = 1;
            record.Event.KeyEvent.uChar.UnicodeChar = VK_ESCAPE;
            record
        };
        let output = GetStdHandle(STD_OUTPUT_HANDLE);
        let mut before: CONSOLE_SCREEN_BUFFER_INFO = std::mem::zeroed();
        let screen = GetConsoleScreenBufferInfo(output, &mut before) != 0;
        let escape = [key(1), key(0)];
        let mut written = 0;
        WriteConsoleInputW(input, escape.as_ptr(), 2, &mut written);
        // Older consoles also put the cursor back where the waiting read began, before what
        // was printed since: once the read has taken the Esc, the cursor goes back where it was.
        if !screen {
            return;
        }
        let until = std::time::Instant::now() + Duration::from_millis(100);
        let mut events = 1;
        while events > 0 && std::time::Instant::now() < until {
            std::thread::sleep(Duration::from_millis(1));
            GetNumberOfConsoleInputEvents(input, &mut events);
        }
        let mut after: CONSOLE_SCREEN_BUFFER_INFO = std::mem::zeroed();
        if events == 0
            && GetConsoleScreenBufferInfo(output, &mut after) != 0
            && (after.dwCursorPosition.X, after.dwCursorPosition.Y)
                != (before.dwCursorPosition.X, before.dwCursorPosition.Y)
        {
            SetConsoleCursorPosition(output, before.dwCursorPosition);
        }
    }
}

static INTERRUPTED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

unsafe extern "system" fn interrupt_control(kind: u32) -> windows_sys::Win32::Foundation::BOOL {
    use windows_sys::Win32::System::Console::{CTRL_BREAK_EVENT, CTRL_CLOSE_EVENT, CTRL_C_EVENT};
    if !matches!(kind, CTRL_C_EVENT | CTRL_BREAK_EVENT | CTRL_CLOSE_EVENT) {
        return 0;
    }
    INTERRUPTED.store(true, Ordering::SeqCst);
    if kind == CTRL_CLOSE_EVENT {
        // Windows ends the process when this returns: hold it while the tool puts things back
        // (it exits from main; the system gives up after a few seconds)
        std::thread::sleep(Duration::from_secs(10));
    }
    1
}

pub fn catch_interrupts() {
    use windows_sys::Win32::System::Console::SetConsoleCtrlHandler;
    // SAFETY: a handler that only stores a flag (and holds the process on a close).
    unsafe { SetConsoleCtrlHandler(Some(interrupt_control), 1) };
}

pub fn interrupted() -> bool {
    INTERRUPTED.load(Ordering::SeqCst)
}

/// The original standard output and error handles, put back when dropped, and the file the
/// standard handles name meanwhile (its own handle, so it stays open while they do).
pub struct OutputRedirect {
    saved: [HANDLE; 2],
    _file: File,
}

impl OutputRedirect {
    pub fn to(file: &File) -> io::Result<OutputRedirect> {
        use std::io::Write;
        use std::os::windows::io::AsRawHandle;
        use windows_sys::Win32::System::Console::{
            GetStdHandle, SetStdHandle, STD_ERROR_HANDLE, STD_OUTPUT_HANDLE,
        };
        let file = file.try_clone()?;
        let _ = io::stdout().flush();
        // SAFETY: plain queries and settings of this process's standard handles; Rust looks
        // them up on every write, so its output follows.
        unsafe {
            let saved = [
                GetStdHandle(STD_OUTPUT_HANDLE),
                GetStdHandle(STD_ERROR_HANDLE),
            ];
            let to = file.as_raw_handle() as HANDLE;
            if SetStdHandle(STD_OUTPUT_HANDLE, to) == 0 || SetStdHandle(STD_ERROR_HANDLE, to) == 0 {
                let e = io::Error::last_os_error();
                SetStdHandle(STD_OUTPUT_HANDLE, saved[0]);
                SetStdHandle(STD_ERROR_HANDLE, saved[1]);
                return Err(e);
            }
            Ok(OutputRedirect { saved, _file: file })
        }
    }
}

impl Drop for OutputRedirect {
    fn drop(&mut self) {
        use std::io::Write;
        use windows_sys::Win32::System::Console::{
            SetStdHandle, STD_ERROR_HANDLE, STD_OUTPUT_HANDLE,
        };
        let _ = io::stdout().flush();
        // SAFETY: putting back the handles saved at the redirect.
        unsafe {
            SetStdHandle(STD_OUTPUT_HANDLE, self.saved[0]);
            SetStdHandle(STD_ERROR_HANDLE, self.saved[1]);
        }
    }
}
