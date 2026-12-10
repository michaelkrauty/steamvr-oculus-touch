// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty
//! What differs between Linux and Windows, behind one interface: the rest of the crate calls these
//! and never the operating system's own APIs directly.

#[cfg(unix)]
mod unix;
#[cfg(unix)]
use unix as os;
#[cfg(windows)]
mod windows;
#[cfg(windows)]
use windows as os;

pub mod fs {
    //! Files that hold the person's calibration and setup: never followed through links, private
    //! to them, and replaced atomically.
    use std::fs::File;
    use std::io;
    use std::path::Path;

    use super::os;

    /// Space available to this user, and the filesystem's capacity, in bytes.
    #[derive(Clone, Copy, Debug)]
    pub struct DiskSpace {
        pub available: u64,
        pub capacity: u64,
    }

    /// A file's containing directory, including a bare name in the current directory.
    pub fn parent_dir(path: &Path) -> &Path {
        path.parent()
            .filter(|parent| !parent.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."))
    }

    /// Queries the filesystem holding an open file. `path` names that same file.
    pub fn disk_space(file: &File, path: &Path) -> io::Result<DiskSpace> {
        os::disk_space(file, path)
    }

    /// Opens `path` for reading without following a link at its end and without blocking on a
    /// special file; the caller checks it is a regular file.
    pub fn open_read_nofollow(path: &Path) -> io::Result<File> {
        os::open_read_nofollow(path)
    }

    /// Opens `path` for reading without blocking on a special file (links are followed).
    pub fn open_read_nonblocking(path: &Path) -> io::Result<File> {
        os::open_read_nonblocking(path)
    }

    /// Creates `path`, which must not exist yet, readable and writable by this user only.
    pub fn create_private(path: &Path) -> io::Result<File> {
        os::create_private(path)
    }

    /// Creates `path` and its parents, new directories private to this user.
    pub fn create_private_dir_all(path: &Path) -> io::Result<()> {
        os::create_private_dir_all(path)
    }

    /// Opens `path` for appending, creating it readable and writable by this user only; a link
    /// at its end is not followed.
    pub fn append_private(path: &Path) -> io::Result<File> {
        os::append_private(path)
    }

    /// Flushes the file at `path` to disk.
    pub fn sync_file(path: &Path) -> io::Result<()> {
        os::sync_file(path)
    }

    /// Makes a rename into `dir` durable, where the platform can.
    pub fn sync_dir(dir: &Path) -> io::Result<()> {
        os::sync_dir(dir)
    }

    /// Renames `from` over `to`, replacing it; on Windows, tried again for a while should
    /// another process hold `to` open.
    pub fn rename_replacing(from: &Path, to: &Path) -> io::Result<()> {
        os::rename_replacing(from, to).map(drop)
    }

    /// `rename_replacing`, telling whether the rename is as durable as the platform makes one:
    /// false on Windows where it could not be written through. On Linux the directory still
    /// needs flushing (`sync_dir`).
    pub fn rename_replacing_durably(from: &Path, to: &Path) -> io::Result<bool> {
        os::rename_replacing(from, to)
    }

    /// `rename_replacing_durably`, tried once.
    pub fn rename_replacing_once(from: &Path, to: &Path) -> io::Result<bool> {
        os::rename_replacing_once(from, to)
    }

    /// Puts directory `stage` in place of `dir`. With `exists`, the two swap, so `stage` then holds
    /// the old contents; without, `dir` must not exist. Atomic where the platform allows it.
    pub fn swap_dir(stage: &Path, dir: &Path, exists: bool) -> io::Result<()> {
        os::swap_dir(stage, dir, exists)
    }

    /// An exclusive advisory lock held on a lock file until dropped.
    pub struct FileLock(#[allow(dead_code)] os::FileLock);

    /// Opens (creating if absent, private to this user, not following links) `path` and acquires
    /// an exclusive blocking lock on it until the returned guard is dropped.
    pub fn lock_file(path: &Path) -> io::Result<FileLock> {
        os::lock_file(path).map(FileLock)
    }
}

pub mod dylib {
    //! Libraries loaded at run time (the OpenVR client from the SteamVR installation).
    use std::ffi::{c_void, CStr};
    use std::path::Path;

    use super::os;

    /// A loaded library, unloaded when dropped.
    pub struct Library(*mut c_void);

    // SAFETY: a library handle is process-wide; loading and lookups are thread-safe on both
    // platforms.
    unsafe impl Send for Library {}

    impl Library {
        /// Loads the library at `path`, or by `path` as a bare name from the system's search path.
        pub fn open(path: &Path) -> Option<Library> {
            let handle = os::dylib_open(path);
            (!handle.is_null()).then(|| Library(handle))
        }

        /// A handle to nothing, for tests that build a client without a library; never drop it.
        #[cfg(all(test, unix))]
        pub(crate) fn null() -> Library {
            Library(std::ptr::null_mut())
        }

        /// The address of `name`, or null.
        pub fn symbol(&self, name: &CStr) -> *mut c_void {
            os::dylib_symbol(self.0, name)
        }
    }

    impl Drop for Library {
        fn drop(&mut self) {
            os::dylib_close(self.0);
        }
    }
}

/// The monotonic clock every cv1touch timestamp uses, in nanoseconds, shared by all processes:
/// CLOCK_MONOTONIC on Linux, the performance counter on Windows.
pub fn now_ns() -> u64 {
    os::now_ns()
}

/// The named pipe for a control endpoint path (UTF-16, no NUL): `\\.\pipe\cv1touch-` and the path
/// with `\` written as `/`, since a pipe name may hold any character but `\`. None if it would pass
/// the 256-character limit. The SteamVR driver builds the same name (driver/src/haptics.cpp).
pub(crate) fn pipe_name(path: &[u16]) -> Option<Vec<u16>> {
    let mut name: Vec<u16> = r"\\.\pipe\cv1touch-".encode_utf16().collect();
    name.extend(path.iter().map(|&c| {
        if c == u16::from(b'\\') {
            u16::from(b'/')
        } else {
            c
        }
    }));
    (name.len() <= 256).then_some(name)
}

/// `ticks` of a counter running at `frequency` per second, in nanoseconds, without overflow.
pub fn ticks_to_ns(ticks: u64, frequency: u64) -> u64 {
    (ticks as u128 * 1_000_000_000 / frequency.max(1) as u128) as u64
}

pub mod shm {
    //! Named shared memory between the daemon (one writer, owning the name) and its readers, with
    //! a wake-up for readers waiting on a counter inside it.
    use std::io;

    use super::os;

    /// A segment this process created and owns; gone when dropped.
    pub struct OwnedSegment(os::OwnedSegment);

    impl OwnedSegment {
        /// Takes `name` for this process (one owner per name at a time), replaces anything left
        /// from an earlier owner, and maps `len` zeroed bytes for reading and writing. `name` is
        /// "/" and one more component, as for POSIX shared memory.
        pub fn create(name: &str, len: usize) -> io::Result<OwnedSegment> {
            os::OwnedSegment::create(name, len).map(OwnedSegment)
        }

        pub fn ptr(&self) -> *mut u8 {
            self.0.ptr()
        }

        /// Wakes the readers waiting on the counter at `word` (inside the segment); call after
        /// changing it.
        pub fn wake(&self, word: *mut u32) {
            self.0.wake(word)
        }

        /// Removes the name, once, so that new readers find nothing; the mapping stays until
        /// drop, which removes the name too. On Windows a name lasts while any process holds the
        /// segment, so there it goes when the readers let go.
        pub fn unlink(&self) {
            self.0.unlink()
        }
    }

    #[derive(Debug)]
    pub enum OpenError {
        /// Nobody owns the name (the daemon is not running).
        NotFound,
        /// The segment is smaller than expected (being created, or another layout).
        TooSmall,
        Io(io::Error),
    }

    /// Another process's segment, mapped read-only.
    pub struct OpenedSegment(os::OpenedSegment);

    impl OpenedSegment {
        pub fn open(name: &str, len: usize) -> Result<OpenedSegment, OpenError> {
            os::OpenedSegment::open(name, len).map(OpenedSegment)
        }

        /// The mapping; only read through it.
        pub fn ptr(&self) -> *mut u8 {
            self.0.ptr()
        }

        /// Waits until the counter at `word` (inside the segment) differs from `last_seen`, a
        /// wake-up arrives, or `timeout_ns` passes.
        pub fn wait(&self, word: *mut u32, last_seen: u32, timeout_ns: u64) {
            self.0.wait(word, last_seen, timeout_ns)
        }
    }
}

pub mod dirs {
    //! Per-user directories. Linux follows the XDG base directories (an empty or relative value is
    //! ignored, as the specification says); Windows keeps everything under %LOCALAPPDATA%, where
    //! SteamVR keeps its openvrpaths and the engine its cache.
    use std::ffi::OsString;
    use std::path::PathBuf;

    #[derive(Debug, PartialEq)]
    pub struct Dirs {
        /// Other programs' per-user configuration (OpenHMD's cache, SteamVR's openvrpaths).
        pub config_home: PathBuf,
        /// cv1touch's configuration: calibration, registration, render offsets, input calibration.
        pub config: PathBuf,
        /// cv1touch's state: IMU biases, recordings, setup and pairing records.
        pub state: PathBuf,
        /// cv1touch's data: the installed SteamVR driver.
        pub data: PathBuf,
    }

    /// The directories for an environment (`var` looks a variable up).
    #[cfg(unix)]
    pub fn resolve(var: &dyn Fn(&str) -> Option<OsString>) -> Dirs {
        let home = PathBuf::from(var("HOME").unwrap_or_default());
        let xdg = |name: &str, fallback: &str| {
            var(name)
                .map(PathBuf::from)
                .filter(|p| p.is_absolute())
                .unwrap_or_else(|| home.join(fallback))
        };
        let config_home = xdg("XDG_CONFIG_HOME", ".config");
        Dirs {
            config: config_home.join("cv1touch"),
            state: xdg("XDG_STATE_HOME", ".local/state").join("cv1touch"),
            data: xdg("XDG_DATA_HOME", ".local/share").join("cv1touch"),
            config_home,
        }
    }

    /// The directories for an environment (`var` looks a variable up). The SteamVR driver finds
    /// the daemon under the same %LOCALAPPDATA%\cv1touch (driver/src/haptics.cpp).
    #[cfg(windows)]
    pub fn resolve(var: &dyn Fn(&str) -> Option<OsString>) -> Dirs {
        let local = var("LOCALAPPDATA")
            .map(PathBuf::from)
            .filter(|p| p.is_absolute())
            .unwrap_or_else(std::env::temp_dir);
        let cv1touch = local.join("cv1touch");
        Dirs {
            config: cv1touch.clone(),
            state: cv1touch.join("state"),
            data: cv1touch.join("data"),
            config_home: local,
        }
    }

    pub fn get() -> Dirs {
        resolve(&|name| std::env::var_os(name))
    }

    /// Where a user looks for a file they were asked to send: the desktop on Windows; on Linux
    /// the desktop folder the user's XDG user directories name, else the home directory.
    #[cfg(windows)]
    pub fn desktop() -> Option<PathBuf> {
        super::os::desktop()
    }

    #[cfg(unix)]
    pub fn desktop() -> Option<PathBuf> {
        Some(desktop_in(&|name| std::env::var_os(name)))
    }

    /// The folder `XDG_DESKTOP_DIR` names in `user-dirs.dirs` (as `xdg-user-dir DESKTOP` reads
    /// it) when that folder exists, else the home directory. The file's values are `"$HOME/..."`
    /// or absolute paths, in double quotes with a backslash before a special character; one that is the home directory itself means the user has no desktop.
    #[cfg(unix)]
    pub fn desktop_in(var: &dyn Fn(&str) -> Option<OsString>) -> PathBuf {
        let home = PathBuf::from(var("HOME").unwrap_or_default());
        let file = std::fs::read_to_string(resolve(var).config_home.join("user-dirs.dirs"));
        file.ok()
            .and_then(|text| {
                let line = text
                    .lines()
                    .find_map(|l| l.trim().strip_prefix("XDG_DESKTOP_DIR="))?;
                let value = line.trim();
                let value = value
                    .strip_prefix('"')
                    .and_then(|v| v.strip_suffix('"'))
                    .unwrap_or(value);
                let (rest, in_home) = match value.strip_prefix("$HOME") {
                    Some(rest) => (rest, true),
                    None => (value, false),
                };
                // a backslash escapes the character after it
                let mut path = String::new();
                let mut chars = rest.chars();
                while let Some(c) = chars.next() {
                    path.push(if c == '\\' { chars.next()? } else { c });
                }
                if in_home {
                    Some(home.join(path.trim_start_matches('/')))
                } else {
                    Some(PathBuf::from(path)).filter(|p| p.is_absolute())
                }
            })
            .filter(|p| p.is_dir())
            .unwrap_or(home)
    }

    /// OpenHMD's cache of sensor and controller configuration, as the engine resolves it
    /// (ohmd_get_config_dir).
    pub fn openhmd() -> PathBuf {
        get().config_home.join("openhmd")
    }
}

pub mod hid {
    //! The headset's HID interfaces (Rift CV1 2833:0031): input reports, one per read with the
    //! report ID first. hidraw on Linux, the HID class driver on Windows; both let the engine and
    //! this process each read every report.
    use std::io;
    use std::path::{Path, PathBuf};
    use std::time::Duration;

    use super::os;

    /// Interrupts a `Device::wait` from another thread.
    pub struct Waker(pub(super) os::Waker);

    impl Waker {
        pub fn new() -> io::Result<Waker> {
            os::Waker::new().map(Waker)
        }

        pub fn wake(&self) {
            self.0.wake()
        }

        /// Clears any pending wakeup, so a later wait does not return for one already handled.
        pub fn clear(&self) {
            self.0.clear()
        }

        /// Waits until this waker or `other` fires, or `timeout` (None: no limit) passes: which
        /// fired, this one as `report`.
        pub fn wait_with(&self, other: &Waker, timeout: Option<Duration>) -> io::Result<Woke> {
            os::wait_wakers(&self.0, &other.0, timeout)
        }
    }

    /// What ended a wait (both may be false: the timeout).
    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
    pub struct Woke {
        pub report: bool,
        pub waker: bool,
    }

    pub struct Device(pub(super) os::HidDevice);

    impl Device {
        /// Opens an interface for reading. Reads never block.
        pub fn open(path: &Path) -> io::Result<Device> {
            os::HidDevice::open(path).map(Device)
        }

        /// Waits until a report is ready, `waker` fires, or `timeout` (None: no limit) passes.
        pub fn wait(&mut self, waker: &Waker, timeout: Option<Duration>) -> io::Result<Woke> {
            self.0.wait(&waker.0, timeout)
        }

        /// The next report already received into `buf` (its length), or None when none is
        /// waiting. An error means the device is gone.
        pub fn try_read(&mut self, buf: &mut [u8]) -> io::Result<Option<usize>> {
            self.0.try_read(buf)
        }
    }

    /// A headset HID interface opened for synchronous feature reports (interface 0).
    pub struct FeatureDevice(pub(super) os::HidFeatureDevice);

    impl FeatureDevice {
        /// Opens an interface for synchronous HID feature get/set requests.
        pub fn open(path: &Path) -> io::Result<FeatureDevice> {
            os::HidFeatureDevice::open(path).map(FeatureDevice)
        }

        /// Sends one feature report; `report[0]` is the report ID.
        pub fn set_feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.set_feature(report)
        }

        /// Reads one feature report; `buf[0]` names the report ID. Returns the bytes filled.
        pub fn get_feature(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            self.0.get_feature(buf)
        }
    }

    /// What the radio thread reads the controllers' reports from: the headset's radio
    /// interface, or another radio in its place.
    pub trait RadioPort {
        /// Waits until a report is ready, `waker` fires, or `timeout` (None: no limit) passes.
        fn wait(&mut self, waker: &Waker, timeout: Option<Duration>) -> io::Result<Woke>;
        /// The next report already received into `buf` (its length), or None when none is
        /// waiting. An error means the radio is gone.
        fn try_read(&mut self, buf: &mut [u8]) -> io::Result<Option<usize>>;
    }

    impl RadioPort for Device {
        fn wait(&mut self, waker: &Waker, timeout: Option<Duration>) -> io::Result<Woke> {
            Device::wait(self, waker, timeout)
        }

        fn try_read(&mut self, buf: &mut [u8]) -> io::Result<Option<usize>> {
            Device::try_read(self, buf)
        }
    }

    /// The headset's HID interface `interface`, if connected: 0 carries the headset's own
    /// reports and the radio commands, 1 the radio's messages.
    pub fn headset_interface(interface: u8) -> Option<PathBuf> {
        os::headset_interface(interface)
    }

    /// Whether a Windows HID device path is the headset's interface `interface`
    /// (\\?\hid#vid_2833&pid_0031&mi_01#...).
    #[cfg_attr(unix, allow(dead_code))]
    pub(crate) fn is_headset_path(path: &str, interface: u8) -> bool {
        let path = path.to_ascii_lowercase();
        path.contains("vid_2833&pid_0031") && path.contains(&format!("&mi_{interface:02}"))
    }
}

pub mod serial {
    //! USB serial ports (CDC ACM): /dev/ttyACM* on Linux, COM ports on Windows. Opening one
    //! raises DTR and sets 115200 baud; nothing is written until the caller writes.
    use std::io;
    use std::path::PathBuf;
    use std::time::Duration;

    use super::os;

    /// A serial port of a USB device, as the system lists it.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub struct Candidate {
        pub path: PathBuf,
        /// The device's own name for itself: its USB product string on Linux, the name it
        /// reported on the bus on Windows (its interface's or its product string).
        pub name: String,
    }

    /// The serial ports of USB devices `vendor`:`product`.
    pub fn ports(vendor: u16, product: u16) -> io::Result<Vec<Candidate>> {
        os::serial_ports(vendor, product)
    }

    pub struct Port(os::SerialPort);

    impl Port {
        pub fn open(path: &std::path::Path) -> io::Result<Port> {
            os::SerialPort::open(path).map(Port)
        }

        /// Bytes received into `buf`, waiting up to `timeout` for the first: 0 when none came.
        /// An error means the port is gone.
        pub fn read(&self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
            self.0.read(buf, timeout)
        }

        pub fn write_all(&self, data: &[u8]) -> io::Result<()> {
            self.0.write_all(data)
        }
    }
}

pub mod system {
    //! The daemon's hold on the machine: its threads' priority and CPUs, its memory, and its
    //! power setting. On Linux: SCHED_OTHER high priority through setpriority or rtkit,
    //! sched_setaffinity and mlockall. On Windows: thread priorities and affinity masks, opting
    //! out of power throttling, and no memory locking.
    use std::io;

    use super::os;

    /// An operating system thread of this process.
    pub type ThreadId = os::ThreadId;

    /// The calling thread.
    pub fn current_thread() -> ThreadId {
        os::current_thread()
    }

    /// The thread of this process with this name, if one is running.
    pub fn thread_named(name: &str) -> Option<ThreadId> {
        os::thread_named(name)
    }

    /// Gives `thread` elevated normal-class scheduling priority without real-time preemption.
    /// On Linux: `SCHED_OTHER` at `nice_level` (typically `-15`..`-10`) through `setpriority`
    /// where RLIMIT_NICE allows it, else rtkit's `MakeThreadHighPriorityWithPID`, avoiding hard
    /// `SCHED_RR` preemption of VR render/game threads and priority inversion on mutexes shared with normal threads. On Windows: maps
    /// `nice_level <= -15` to time-critical priority and higher values to highest normal priority.
    /// Says what it set, for the log.
    pub fn make_high_priority(thread: ThreadId, nice_level: i32) -> Result<String, String> {
        os::make_high_priority(thread, nice_level)
    }

    /// The nice level `thread` of this process runs at; None on Windows or once it has ended.
    pub fn nice_level(thread: ThreadId) -> Option<i32> {
        os::nice_level(thread)
    }

    /// The CPUs `thread` may run on (on Windows, within processor group 0: the first 64).
    pub fn allowed_cpus(thread: ThreadId) -> io::Result<Vec<usize>> {
        os::allowed_cpus(thread)
    }

    /// Restricts `thread` to `cpus`, which must be among its allowed ones.
    pub fn set_cpus(thread: ThreadId, cpus: &[usize]) -> io::Result<()> {
        os::set_cpus(thread, cpus)
    }

    /// Keeps the process's pages in RAM once touched, where the platform can: a page swapped out
    /// costs a disk read on whichever thread touches it next. Only touched pages, not the whole
    /// address space (the mapped libraries reserve far more than they use).
    /// Ok(false): skipped, because a finite RLIMIT_MEMLOCK would make later mappings fail.
    pub fn lock_memory() -> io::Result<bool> {
        os::lock_memory()
    }

    /// The operating system and its version, for a report: "Arch Linux, Linux 7.2.9-arch1-1
    /// x86_64", "Windows 11 Professional 24H2 (build 26100.6584)".
    pub fn description() -> String {
        os::system_description()
    }

    /// 64 random bits from the operating system.
    pub fn random_u64() -> io::Result<u64> {
        os::random_u64()
    }

    /// Keeps Windows from running the process in its power-saving efficiency mode, which slows
    /// a background process's threads; nothing to do on Linux.
    pub fn opt_out_of_throttling() -> io::Result<()> {
        os::opt_out_of_throttling()
    }
}

pub mod console {
    //! The terminal a command-line tool talks to. Lines typed at it are read on a thread of their
    //! own, so that waiting for one ends at a timeout or an interrupt: on Windows a console's
    //! input is ready at the first key, and a read then blocks until Enter. Interrupts set a flag
    //! instead of ending the process: SIGINT, SIGTERM and SIGHUP on Linux; Ctrl+C, Ctrl+Break and
    //! closing the console on Windows.
    use std::fs::File;
    use std::io::{self, BufRead, IsTerminal};
    use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
    use std::sync::{Mutex, OnceLock};
    use std::time::Duration;

    use super::os;

    /// What a wait for a typed line found.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub enum Line {
        Typed(String),
        /// The input ended (or failed). From a pipe or a file no line comes after it; at a
        /// terminal it was Ctrl+D (Ctrl+Z on Windows), and typing goes on.
        Closed,
        NotYet,
    }

    /// Lines read from a source on a thread of their own.
    pub struct Lines {
        lines: Mutex<Receiver<Line>>,
        /// Lets the reader go on once an end of input it reported has been taken.
        resume: Sender<()>,
    }

    impl Lines {
        /// With `terminal`, an end of input ends only the read it interrupts, as Ctrl+D does at a
        /// terminal; the reader reads on once the end has been taken (so an input that keeps
        /// ending, a terminal that hung up, is read once per wait, not in a loop).
        pub fn spawn(mut source: impl BufRead + Send + 'static, terminal: bool) -> Lines {
            let (tx, rx) = mpsc::channel();
            let (resume, resumed) = mpsc::channel();
            std::thread::Builder::new()
                .name("cv1t-input".into())
                .spawn(move || loop {
                    let mut line = Vec::new();
                    match source.read_until(b'\n', &mut line) {
                        // an end of input, or a failed read (a character the console cannot
                        // give): at a terminal it ends this wait only
                        Ok(0) | Err(_) if terminal => {
                            if tx.send(Line::Closed).is_err() || resumed.recv().is_err() {
                                break;
                            }
                        }
                        // dropping the sender: every wait from now on reads as closed
                        Ok(0) | Err(_) => break,
                        Ok(_) => {
                            let line = String::from_utf8_lossy(&line).into_owned();
                            if tx.send(Line::Typed(line)).is_err() {
                                break;
                            }
                        }
                    }
                })
                .expect("start the input reader");
            Lines {
                lines: Mutex::new(rx),
                resume,
            }
        }

        /// The next line, waiting up to `timeout` for it.
        pub fn next(&self, timeout: Duration) -> Line {
            match self.lines.lock().unwrap().recv_timeout(timeout) {
                Ok(Line::Closed) => {
                    let _ = self.resume.send(());
                    Line::Closed
                }
                Ok(line) => line,
                Err(RecvTimeoutError::Timeout) => Line::NotYet,
                Err(RecvTimeoutError::Disconnected) => Line::Closed,
            }
        }

        /// Drops the lines read and not yet taken.
        pub fn discard(&self) {
            let lines = self.lines.lock().unwrap();
            while let Ok(line) = lines.try_recv() {
                if line == Line::Closed {
                    let _ = self.resume.send(());
                }
            }
        }
    }

    fn stdin() -> &'static Lines {
        static LINES: OnceLock<Lines> = OnceLock::new();
        LINES.get_or_init(|| {
            Lines::spawn(io::BufReader::new(io::stdin()), io::stdin().is_terminal())
        })
    }

    /// The next line typed at the terminal (or read from standard input), waiting up to
    /// `timeout`. All reads of standard input go through here once one has.
    pub fn next_line(timeout: Duration) -> Line {
        stdin().next(timeout)
    }

    /// The next line typed, however long it takes; None once the input ends or, with
    /// interrupts caught, at an interrupt.
    pub fn wait_line() -> Option<String> {
        loop {
            match next_line(Duration::from_millis(200)) {
                Line::Typed(line) => return Some(line),
                Line::Closed => return None,
                Line::NotYet if interrupted() => return None,
                Line::NotYet => {}
            }
        }
    }

    /// Drops what was typed before a prompt, the lines read and the unfinished one the terminal
    /// still holds, so that an Enter pressed during a capture cannot answer the next question.
    pub fn discard_typed_ahead() {
        // the terminal first: a line the reader takes from it meanwhile is then dropped too
        os::flush_console_input();
        stdin().discard();
    }

    /// From now on interrupts set the flag `interrupted` reads instead of ending the process.
    pub fn catch_interrupts() {
        os::catch_interrupts();
    }

    pub fn interrupted() -> bool {
        os::interrupted()
    }

    /// The width in columns of the terminal standard output writes to; None when it is not a
    /// terminal.
    pub fn width() -> Option<usize> {
        os::console_width()
    }

    /// Whether this process is the only one at its console, so that Windows closes the window
    /// when it ends: a program started from Explorer or as an administrator by `run_elevated`
    /// gets a console of its own, whose output vanishes with it. On Linux the terminal stays:
    /// false.
    pub fn closes_with_us() -> bool {
        os::console_closes_with_us()
    }

    /// Sends standard output and error to `to` until the guard is dropped, which puts them back.
    /// On Windows only the process's standard handles move: this process's Rust output and the
    /// programs it starts follow them, but a loaded library's C runtime writes where it did.
    pub fn redirect_output(to: &File) -> io::Result<OutputRedirect> {
        os::OutputRedirect::to(to).map(|guard| OutputRedirect { _guard: guard })
    }

    /// Output going to a file; the guard holds its own handle to it.
    pub struct OutputRedirect {
        _guard: os::OutputRedirect,
    }

    /// Standard output for one writer alone: a handle to it, with standard output itself sent
    /// to standard error until the guard is dropped, so that nothing else this process or a
    /// program it starts prints ends up among what the handle writes.
    pub fn reserve_stdout() -> io::Result<(File, OutputRedirect)> {
        use std::io::Write;
        let _ = io::stdout().flush();
        #[cfg(unix)]
        let copy = |s: &dyn std::os::fd::AsFd| s.as_fd().try_clone_to_owned().map(File::from);
        #[cfg(windows)]
        let copy = |s: &dyn std::os::windows::io::AsHandle| {
            s.as_handle().try_clone_to_owned().map(File::from)
        };
        let out = copy(&io::stdout())?;
        let guard = redirect_output(&copy(&io::stderr())?)?;
        Ok((out, guard))
    }
}

pub mod shutdown {
    //! Requests to stop the daemon: SIGINT and SIGTERM on Linux; on Windows the console's
    //! control events: Ctrl+C, Ctrl+Break, closing the console, and logoff and shutdown, which
    //! Windows sends only to a console process that has not loaded user32.
    use std::io;
    use std::time::Duration;

    use super::os;

    pub struct Requests(os::ShutdownRequests);

    impl Requests {
        /// Takes the requests over from their default (ending the process at once). On Linux,
        /// call it before starting threads: they inherit the blocked signals. On Windows the
        /// default is back once this is dropped.
        pub fn take() -> io::Result<Requests> {
            os::ShutdownRequests::take().map(Requests)
        }

        /// Waits up to `timeout` for a request; what it was ("signal 15", "Ctrl+C").
        pub fn wait(&self, timeout: Duration) -> Option<String> {
            self.0.wait(timeout)
        }
    }
}

pub mod ipc {
    //! The control channel: one stream per request, private to this user (a Unix-domain socket on
    //! Linux, a named pipe on Windows), and the lock that keeps one daemon per user.
    use std::io::{self, Read, Write};
    use std::path::{Path, PathBuf};
    use std::time::{Duration, Instant};

    use super::os;

    /// Where this user's daemon keeps its control endpoint and locks.
    pub fn runtime_dir() -> PathBuf {
        os::runtime_dir()
    }

    /// A control endpoint path that no Linux socket address can hold.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub struct PathTooLong {
        /// The full endpoint that was rejected.
        pub path: PathBuf,
        /// The path's length in bytes.
        pub bytes: usize,
        /// The most bytes a socket address holds.
        pub limit: usize,
    }

    impl std::fmt::Display for PathTooLong {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(
                f,
                "control socket path is too long ({} bytes; limit {} bytes). The path is {}",
                self.bytes,
                self.limit,
                self.path.display()
            )
        }
    }

    impl std::error::Error for PathTooLong {}

    /// Whether `endpoint` is longer than a Linux socket address holds: `sun_path` keeps one of its
    /// 108 bytes for the terminating NUL. Never on Windows, where the endpoint only names a pipe.
    pub fn path_too_long(endpoint: &Path) -> Option<PathTooLong> {
        #[cfg(unix)]
        {
            use std::os::unix::ffi::OsStrExt;
            let bytes = endpoint.as_os_str().as_bytes().len();
            let limit = os::SOCKET_PATH_LIMIT;
            (bytes > limit).then(|| PathTooLong {
                path: endpoint.to_owned(),
                bytes,
                limit,
            })
        }
        #[cfg(windows)]
        {
            let _ = endpoint;
            None
        }
    }

    /// A second Linux control socket beside the poses, visible inside Steam's container.
    #[cfg(unix)]
    pub fn container_socket_path() -> PathBuf {
        os::container_socket_path()
    }

    /// Removes only this user's private socket. Hold the daemon's instance lock until after this.
    #[cfg(unix)]
    pub fn unlink_private_socket(endpoint: &Path) -> io::Result<()> {
        os::unlink_private_socket(endpoint)
    }

    pub use super::os::Lock;

    /// An exclusive lock on `path` (created if missing), released as soon as the returned [`Lock`]
    /// is dropped. Fails at once ([`io::ErrorKind::WouldBlock`]) while another holder has it. On
    /// Unix, closing the file alone would not release it while a child being started still has a
    /// copy of the descriptor.
    pub fn lock_exclusive(path: &Path) -> io::Result<Lock> {
        os::lock_exclusive(path)
    }

    pub(super) fn remaining(until: Instant) -> io::Result<Duration> {
        until
            .checked_duration_since(Instant::now())
            .filter(|left| !left.is_zero())
            .ok_or_else(|| io::Error::from(io::ErrorKind::TimedOut))
    }

    pub struct Connection(pub(super) os::Connection, Option<Instant>);

    impl Connection {
        /// Connects to the listener at `endpoint`; NotFound when nobody listens there, and
        /// PermissionDenied when another account does.
        pub fn connect(endpoint: &Path) -> io::Result<Connection> {
            os::Connection::connect(endpoint).map(|stream| Connection(stream, None))
        }

        /// The same deadline bounds connecting and every subsequent read and write.
        pub fn connect_until(endpoint: &Path, until: Instant) -> io::Result<Connection> {
            remaining(until)?;
            let stream = os::Connection::connect_until(endpoint, until)?;
            remaining(until)?;
            Ok(Connection(stream, Some(until)))
        }

        /// How long a read or a write may wait (None: as long as it takes).
        pub fn set_timeout(&mut self, timeout: Option<Duration>) -> io::Result<()> {
            self.0.set_timeout(timeout)
        }

        fn prepare(&mut self) -> io::Result<()> {
            if let Some(until) = self.1 {
                self.0.set_timeout(Some(remaining(until)?))?;
            }
            Ok(())
        }

        fn completed(&self, result: io::Result<usize>) -> io::Result<usize> {
            if let Some(until) = self.1 {
                remaining(until)?;
                if result
                    .as_ref()
                    .is_err_and(|e| e.kind() == io::ErrorKind::WouldBlock)
                {
                    return Err(io::Error::from(io::ErrorKind::TimedOut));
                }
            }
            result
        }
    }

    impl Read for Connection {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            self.prepare()?;
            let result = self.0.read(buf);
            self.completed(result)
        }
    }

    impl Write for Connection {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.prepare()?;
            let result = self.0.write(buf);
            self.completed(result)
        }

        fn flush(&mut self) -> io::Result<()> {
            self.prepare()?;
            self.0.flush()
        }
    }

    pub struct Listener(pub(super) os::Listener);

    impl Listener {
        /// A 0600 socket in a real directory owned by this user with mode 0700. Hold the daemon's
        /// instance lock first: only then may a stale socket left by a crash be replaced.
        #[cfg(unix)]
        pub fn bind_private(endpoint: &Path) -> io::Result<Listener> {
            os::Listener::bind_private(endpoint).map(Listener)
        }

        /// Listens at `endpoint`, reachable by this user only. A stale endpoint left by a crashed
        /// owner is replaced: hold the daemon's lock first, so there is no live one.
        pub fn bind(endpoint: &Path) -> io::Result<Listener> {
            os::Listener::bind(endpoint).map(Listener)
        }

        /// The next connection; with `wait` false, WouldBlock when none is pending.
        pub fn accept(&mut self, wait: bool) -> io::Result<Connection> {
            self.0.accept(wait).map(|stream| Connection(stream, None))
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        fn pair(tag: &str) -> (Connection, Connection, crate::socket_dir::SocketDir) {
            let dir = crate::socket_dir::SocketDir::new();
            let path = dir.path().join(format!("{tag}.sock"));
            let mut listener = Listener::bind(&path).unwrap();
            let client = Connection::connect(&path).unwrap();
            let server = listener.accept(true).unwrap();
            (client, server, dir)
        }

        #[test]
        fn an_expired_request_does_not_consume_its_reply() {
            let (mut client, mut server, dir) = pair("read");
            server.write_all(b"x").unwrap();
            drop(server);
            client.1 = Some(Instant::now() - Duration::from_secs(1));
            let mut byte = [0];
            assert_eq!(
                client.read(&mut byte).unwrap_err().kind(),
                io::ErrorKind::TimedOut
            );
            client.1 = None;
            client.read_exact(&mut byte).unwrap();
            assert_eq!(byte, *b"x");
            drop(client);
            drop(dir);
        }

        #[test]
        fn an_expired_request_does_not_write_its_command() {
            let (mut client, mut server, dir) = pair("write");
            client.1 = Some(Instant::now() - Duration::from_secs(1));
            assert_eq!(
                client.write(b"x").unwrap_err().kind(),
                io::ErrorKind::TimedOut
            );
            drop(client);
            let mut bytes = Vec::new();
            server.read_to_end(&mut bytes).unwrap();
            assert!(bytes.is_empty(), "{bytes:?}");
            drop(server);
            drop(dir);
        }
    }
}

pub mod usb {
    //! The USB devices of one maker, and the driver the system runs each with: whether the engine
    //! can open the sensors depends on it.
    use std::io;

    use super::os;

    /// Whether the WinUSB interface is registered and active.
    #[cfg_attr(unix, allow(dead_code))]
    pub fn winusb_interface_active(id: &str, whole_device: bool) -> bool {
        os::winusb_interface_active(id, whole_device)
    }

    /// A USB device, or one of its interfaces, as the system lists it.
    #[derive(Debug, Clone, PartialEq, Eq, serde::Serialize)]
    pub struct Node {
        /// The system's name for it: the device instance ID on Windows
        /// ("USB\VID_2833&PID_0211\..."), the sysfs name on Linux ("1-2", or "1-2:1.0" for an
        /// interface).
        pub id: String,
        pub product: u16,
        /// How the device or the system describes it.
        pub name: String,
        /// The driver it runs with, if any.
        pub driver: Option<String>,
        /// Why Windows does not run it: its Device Manager problem code (28: no driver).
        pub problem: Option<u32>,
        /// The `id` of what it hangs off: an interface's device; on Windows a device's hub too.
        pub parent: Option<String>,
    }

    /// A Rift sensor's USB presence, without opening or claiming its USB interfaces.
    #[derive(Debug, Clone, PartialEq, Eq, Hash)]
    pub struct Sensor {
        pub serial: String,
        /// Identifies this attachment; a new USB address at the same port is a new attachment.
        pub attachment: String,
        /// Permissions or drivers are ready for the engine to attempt opening it.
        pub ready: bool,
    }

    /// The present devices of the USB vendor `vendor`, and their interfaces (on Windows, also
    /// the HID collections of their HID interfaces): on Linux each device before its interfaces,
    /// on Windows by `id`.
    pub fn devices(vendor: u16) -> io::Result<Vec<Node>> {
        os::usb_devices(vendor)
    }

    /// The identity read from SetupAPI, filtered to the requested maker's USB/HID nodes.
    #[cfg_attr(unix, allow(dead_code))]
    pub(crate) fn instance(
        vendor: u16,
        id: io::Result<String>,
    ) -> io::Result<Option<(String, u16)>> {
        let id = id?;
        let upper = id.to_uppercase();
        if !(upper.starts_with("USB\\") || upper.starts_with("HID\\")) {
            return Ok(None);
        }
        let hardware = upper.split('\\').nth(1).unwrap_or_default();
        let part = |prefix: &str| {
            hardware
                .split('&')
                .find_map(|part| part.strip_prefix(prefix))
        };
        let invalid = || io::Error::new(io::ErrorKind::InvalidData, "invalid USB device identity");
        let hex = |value: &str| -> io::Result<u16> {
            if value.len() != 4 {
                return Err(invalid());
            }
            u16::from_str_radix(value, 16).map_err(|_| invalid())
        };
        let Some(found_vendor) = part("VID_") else {
            return Ok(None);
        };
        if hex(found_vendor)? != vendor {
            return Ok(None);
        }
        let product = hex(part("PID_").ok_or_else(invalid)?)?;
        Ok(Some((id, product)))
    }

    /// Present Rift CV1 sensors and whether their USB permissions or drivers are ready.
    pub fn sensors() -> io::Result<Vec<Sensor>> {
        os::usb_sensors()
    }

    pub(crate) fn sensor_serial(serial: &str) -> bool {
        !serial.is_empty() && serial.len() < 32 && serial.bytes().all(|b| b.is_ascii_alphanumeric())
    }

    #[cfg(any(windows, test))]
    pub(crate) struct WindowsSensorNode {
        pub node: Node,
        pub arrival: Option<u64>,
        pub started: Option<bool>,
        pub interface: bool,
        /// Usbccgp grouped the CV1 control/video interfaces into one IAD function node.
        pub grouped: bool,
    }

    /// CV1's IAD groups interfaces 0 and 1 with function class FF/03/00. Windows derives
    /// the function node's compatible IDs from the IAD, not the individual FF/01/00
    /// control interface. A lone MI_00 without that evidence is still incomplete.
    #[cfg(any(windows, test))]
    pub(crate) fn cv1_grouped_function(id: &str, compatible: &[u16]) -> bool {
        id.to_ascii_uppercase()
            .starts_with(r"USB\VID_2833&PID_0211&MI_00\")
            && compatible.ends_with(&[0, 0])
            && compatible.split(|c| *c == 0).any(|id| {
                String::from_utf16(id)
                    .is_ok_and(|id| id.eq_ignore_ascii_case(r"USB\Class_FF&SubClass_03&Prot_00"))
            })
    }

    #[cfg(any(windows, test))]
    pub(crate) fn sensors_on_windows(nodes: &[WindowsSensorNode]) -> Vec<Sensor> {
        let winusb = |n: &WindowsSensorNode| {
            n.started == Some(true)
                && n.interface
                && n.node.problem.is_none()
                && n.node
                    .driver
                    .as_deref()
                    .is_some_and(|d| d.eq_ignore_ascii_case("winusb"))
        };
        nodes
            .iter()
            .filter_map(|n| {
                let id = n.node.id.to_ascii_uppercase();
                if n.node.product != 0x0211 || !id.starts_with(r"USB\VID_2833&PID_0211\") {
                    return None;
                }
                let serial = n.node.id.rsplit('\\').next()?;
                if !sensor_serial(serial) {
                    return None;
                }
                let mut interfaces = nodes
                    .iter()
                    .filter(|i| {
                        i.node
                            .parent
                            .as_deref()
                            .is_some_and(|p| p.eq_ignore_ascii_case(&n.node.id))
                            && i.node.id.to_ascii_uppercase().contains("&MI_")
                    })
                    .peekable();
                let ready = n.arrival.is_some()
                    && n.started == Some(true)
                    && n.node.problem.is_none()
                    && if interfaces.peek().is_none() {
                        winusb(n)
                    } else {
                        let mut count = 0;
                        let mut grouped = false;
                        let mut ready = true;
                        for interface in interfaces {
                            count += 1;
                            grouped |= interface.grouped;
                            ready &= winusb(interface);
                        }
                        (count >= 2 || grouped) && ready
                    };
                Some(Sensor {
                    serial: serial.to_string(),
                    attachment: n
                        .arrival
                        .map(|arrival| format!("{id}@{arrival:016x}"))
                        .unwrap_or_default(),
                    ready,
                })
            })
            .collect()
    }

    #[cfg(any(windows, test))]
    pub(crate) fn winusb_interface_ready(
        whole_device: bool,
        registered: &[u16],
        mut present: impl FnMut(u128) -> bool,
    ) -> bool {
        if whole_device {
            // libusb's device pass opens a whole-device WinUSB driver by this standard interface.
            return present(0xa5dcbf10_6530_11d2_901f_00c04fb951ed);
        }
        // Its generic pass discovers the first DeviceInterfaceGUIDs/DeviceInterfaceGUID entry
        // for a composite interface. A later active entry cannot make an inactive first ready.
        let Some(entry) = registered.get(..38) else {
            return false;
        };
        if entry[0] != u16::from(b'{') || entry[37] != u16::from(b'}') {
            return false;
        }
        let mut guid = 0u128;
        for (i, &c) in entry.iter().enumerate().take(37).skip(1) {
            if [9, 14, 19, 24].contains(&i) {
                if c != u16::from(b'-') {
                    return false;
                }
            } else {
                let digit = match c {
                    0x30..=0x39 => c - 0x30,
                    0x41..=0x46 => c - 0x41 + 10,
                    0x61..=0x66 => c - 0x61 + 10,
                    _ => return false,
                };
                guid = (guid << 4) | u128::from(digit);
            }
        }
        present(guid)
    }

    /// The device interface a device node set up by `use_winusb` is offered under (Windows):
    /// libusb finds a WinUSB device by the interface its registry entry names.
    pub const WINUSB_INTERFACE: &str = "{00CFBFC2-E6AB-4A1F-98D6-1E197D3841CC}";

    /// Gives the device node `id` Windows' own WinUSB driver, the "WinUsb Device" of the
    /// Microsoft-signed winusb.inf, as choosing it in Device Manager does, offered under
    /// `WINUSB_INTERFACE`. No other driver or certificate is installed. True when Windows could
    /// not restart the device (a program holds it) and needs a restart to finish. Needs an
    /// administrator. Linux has no such step (udev rules give access): Unsupported.
    pub fn use_winusb(id: &str) -> io::Result<bool> {
        os::use_winusb(id)
    }

    /// Whether `use_winusb` set up the device node `id`: it names `WINUSB_INTERFACE`.
    pub fn set_up_by_us(id: &str) -> bool {
        os::set_up_by_us(id)
    }

    /// Takes the device node `id` out and finds it again, as Device Manager's "Uninstall
    /// device" does: Windows then gives it the driver it would choose itself, or none. True when
    /// Windows needs a restart to finish, as `use_winusb` says. Needs an administrator;
    /// Unsupported on Linux.
    pub fn remove_driver(id: &str) -> io::Result<bool> {
        os::remove_driver(id)
    }

    /// Whether this process may open the device `id` the way the engine does (Linux: its file
    /// under /dev/bus/usb, for reading and writing, which the udev rules allow the active
    /// session): PermissionDenied when not. On Windows the driver decides: Unsupported.
    pub fn can_open(id: &str) -> io::Result<()> {
        os::can_open(id)
    }
    #[cfg(test)]
    mod hotplug_tests {
        use super::*;
        #[test]
        fn hotplug_windows_groups_interfaces_and_waits_for_both_winusb_drivers() {
            let root = r"USB\VID_2833&PID_0211\SENSORALPHA";
            let node = |id: &str, driver: Option<&str>, parent: Option<&str>| WindowsSensorNode {
                arrival: Some(1),
                started: Some(true),
                interface: true,
                grouped: false,
                node: Node {
                    id: id.into(),
                    product: 0x0211,
                    name: String::new(),
                    driver: driver.map(String::from),
                    problem: None,
                    parent: parent.map(String::from),
                },
            };
            let mut nodes = vec![node(root, Some("usbccgp"), None)];
            assert_eq!(sensors_on_windows(&nodes).len(), 1);
            assert!(!sensors_on_windows(&nodes)[0].ready);
            nodes.push(node(
                r"USB\VID_2833&PID_0211&MI_00\INTERFACEA",
                Some("WinUSB"),
                Some(root),
            ));
            assert!(!sensors_on_windows(&nodes)[0].ready);
            nodes.push(node(
                r"USB\VID_2833&PID_0211&MI_01\INTERFACEB",
                Some("winusb"),
                Some(root),
            ));
            assert!(sensors_on_windows(&nodes)[0].ready);
            assert_eq!(sensors_on_windows(&nodes)[0].serial, "SENSORALPHA");
            nodes[2].node.problem = Some(28);
            assert!(!sensors_on_windows(&nodes)[0].ready);
            nodes.truncate(1);
            nodes[0].node.driver = Some("WinUSB".into());
            assert!(sensors_on_windows(&nodes)[0].ready);
            nodes[0].node.id = r"USB\VID_1234&PID_0211\OTHER".into();
            assert!(sensors_on_windows(&nodes).is_empty());
        }
        #[test]
        fn hotplug_windows_checks_the_registered_guids_including_other_driver_setups() {
            let alpha = 0x11223344_5566_7788_99aa_bbccddeeff00;
            let registered: Vec<_> = "{11223344-5566-7788-99AA-BBCCDDEEFF00}\0{22334455-6677-8899-AABB-CCDDEEFF0011}\0\0".encode_utf16().collect();
            let mut queried = Vec::new();
            assert!(winusb_interface_ready(false, &registered, |guid| {
                queried.push(guid);
                guid == alpha
            }));
            assert_eq!(queried, [alpha]);
            assert!(!winusb_interface_ready(false, &registered, |_| false));
            // libusb accepts REG_SZ, MULTI_SZ and concatenated registrations, without a final NUL.
            for separator in ["", "\0", "\0\0"] {
                let entries = format!("{{11223344-5566-7788-99AA-BBCCDDEEFF00}}{separator}{{22334455-6677-8899-AABB-CCDDEEFF0011}}");
                assert!(winusb_interface_ready(
                    false,
                    &entries.encode_utf16().collect::<Vec<_>>(),
                    |guid| guid == alpha
                ));
            }
            for invalid in [
                "",
                "\0\0",
                "not a GUID",
                "{11223344-5566-7788-99AA-BBCCDDEEFF0Z}",
                "{11223344_5566-7788-99AA-BBCCDDEEFF00}",
            ] {
                assert!(!winusb_interface_ready(
                    false,
                    &invalid.encode_utf16().collect::<Vec<_>>(),
                    |_| panic!("invalid registrations cannot be ready")
                ));
            }
        }

        #[test]
        fn hotplug_windows_does_not_consume_an_attempt_for_only_a_second_active_guid() {
            let raw: Vec<_> = "{11223344-5566-7788-99AA-BBCCDDEEFF00}\0{22334455-6677-8899-AABB-CCDDEEFF0011}\0\0".encode_utf16().collect();
            let mut queried = Vec::new();
            assert!(!winusb_interface_ready(false, &raw, |guid| {
                queried.push(guid);
                guid == 0x22334455_6677_8899_aabb_ccddeeff0011
            }));
            assert_eq!(queried, [0x11223344_5566_7788_99aa_bbccddeeff00]);
            let bad_first: Vec<_> = "bad}\0{11223344-5566-7788-99AA-BBCCDDEEFF00}"
                .encode_utf16()
                .collect();
            assert!(!winusb_interface_ready(false, &bad_first, |_| panic!(
                "a malformed first registration is unready"
            )));
        }

        #[test]
        fn hotplug_windows_whole_device_uses_the_standard_active_usb_interface() {
            let mut queried = Vec::new();
            assert!(winusb_interface_ready(true, &[], |guid| {
                queried.push(guid);
                guid == 0xa5dcbf10_6530_11d2_901f_00c04fb951ed
            }));
            assert_eq!(queried, [0xa5dcbf10_6530_11d2_901f_00c04fb951ed]);
            assert!(!winusb_interface_ready(true, &[], |_| false));
        }

        fn whole_sensor() -> WindowsSensorNode {
            WindowsSensorNode {
                node: Node {
                    id: r"USB\VID_2833&PID_0211\SENSORALPHA".into(),
                    product: 0x0211,
                    name: String::new(),
                    driver: Some("WinUSB".into()),
                    problem: None,
                    parent: None,
                },
                arrival: Some(1),
                started: Some(true),
                interface: true,
                grouped: false,
            }
        }

        #[test]
        fn hotplug_windows_accepts_the_cv1_iad_as_one_function_not_two_nodes() {
            let mut parent = whole_sensor();
            parent.node.driver = Some("usbccgp".into());
            let mut function = whole_sensor();
            function.node.id = r"USB\VID_2833&PID_0211&MI_00\FUNCTION".into();
            function.node.parent = Some(parent.node.id.clone());
            let compatible: Vec<_> =
                "USB\\Class_FF&SubClass_03&Prot_00\0USB\\Class_FF&SubClass_03\0USB\\Class_FF\0\0"
                    .encode_utf16()
                    .collect();
            function.grouped = cv1_grouped_function(&function.node.id, &compatible);
            assert!(function.grouped);
            let mut nodes = vec![parent, function];
            assert!(sensors_on_windows(&nodes)[0].ready);
            nodes[1].grouped = false;
            assert!(!sensors_on_windows(&nodes)[0].ready);
            nodes[1].grouped = true;
            nodes[1].interface = false;
            assert!(!sensors_on_windows(&nodes)[0].ready);
            nodes[1].interface = true;
            nodes[1].node.problem = Some(10);
            assert!(!sensors_on_windows(&nodes)[0].ready);
            nodes[1].node.problem = None;
            nodes[1].started = Some(false);
            assert!(!sensors_on_windows(&nodes)[0].ready);
        }

        #[test]
        fn hotplug_windows_iad_identity_is_specific_and_case_insensitive() {
            let id = r"usb\vid_2833&pid_0211&mi_00\function";
            let compatible: Vec<_> = "usb\\class_ff&subclass_03&prot_00\0\0"
                .encode_utf16()
                .collect();
            assert!(cv1_grouped_function(id, &compatible));
            for other in [
                id.replace("mi_00", "mi_01"),
                id.replace("2833", "1234"),
                id.replace("0211", "0001"),
            ] {
                assert!(!cv1_grouped_function(&other, &compatible));
            }
            for other in [
                "",
                "USB\\Class_FF&SubClass_01&Prot_00\0\0",
                "USB\\Class_FF&SubClass_03\0\0",
                "USB\\Class_FF&SubClass_03&Prot_00",
            ] {
                assert!(!cv1_grouped_function(
                    id,
                    &other.encode_utf16().collect::<Vec<_>>()
                ));
            }
        }

        #[test]
        fn hotplug_windows_instance_spelling_does_not_change_the_attachment() {
            let mut nodes = vec![whole_sensor()];
            let original = sensors_on_windows(&nodes);
            nodes[0].node.id.make_ascii_lowercase();
            let lower = sensors_on_windows(&nodes);
            assert!(original[0].ready && lower[0].ready);
            assert!(original[0].serial.eq_ignore_ascii_case(&lower[0].serial));
            assert_eq!(lower[0].serial, "sensoralpha");
            assert_eq!(original[0].attachment, lower[0].attachment);
        }

        #[test]
        fn hotplug_windows_arrival_changes_even_when_the_instance_id_does_not() {
            use crate::sensor_hotplug::{Monitor, DEBOUNCE_NS};
            let mut nodes = vec![whole_sensor()];
            let initial = sensors_on_windows(&nodes);
            let id = nodes[0].node.id.clone();
            let mut monitor = Monitor::new(Ok(initial.clone()), &[]);
            nodes[0].arrival = Some(2);
            let returned = sensors_on_windows(&nodes);
            assert_eq!(nodes[0].node.id, id);
            assert_ne!(initial[0].attachment, returned[0].attachment);
            assert!(monitor.update(1, Ok(returned.clone()), &[]).is_none());
            let change = monitor
                .update(DEBOUNCE_NS + 1, Ok(returned.clone()), &[])
                .unwrap();
            assert_eq!(change.unplugged, ["SENSORALPHA"]);
            assert_eq!(change.plugged, returned);
            assert!(monitor.waits_for_engine_start());
            monitor.before_open();
            monitor.opened();
            assert!(!monitor.wants_open());
        }

        #[test]
        fn hotplug_windows_waits_for_active_interfaces_and_successful_started_status() {
            use crate::sensor_hotplug::{Monitor, DEBOUNCE_NS};
            for missing in ["interface", "status", "started", "arrival"] {
                let mut nodes = vec![whole_sensor()];
                match missing {
                    "interface" => nodes[0].interface = false,
                    "status" => nodes[0].started = None,
                    "started" => nodes[0].started = Some(false),
                    "arrival" => nodes[0].arrival = None,
                    _ => unreachable!(),
                }
                let listed = sensors_on_windows(&nodes);
                assert!(!listed[0].ready, "{missing}");
                let mut monitor = Monitor::new(Ok(listed), &[]);
                assert!(!monitor.waits_for_engine_start());
                nodes[0] = whole_sensor();
                let ready = sensors_on_windows(&nodes);
                assert!(ready[0].ready);
                assert!(monitor.update(1, Ok(ready.clone()), &[]).is_none());
                monitor
                    .update(DEBOUNCE_NS + 1, Ok(ready.clone()), &[])
                    .unwrap();
                assert!(monitor.waits_for_engine_start());
                monitor.before_open();
                monitor.opened();
                assert!(monitor.update(2 * DEBOUNCE_NS, Ok(ready), &[]).is_none());
                assert!(!monitor.wants_open());
            }
        }
    }
}

pub mod sound {
    //! Sounds the command-line tool marks timed steps with.
    use super::os;

    /// Plays `wav`, a WAV file's bytes, to its end: through PipeWire or PulseAudio (paplay) on
    /// Linux, the default output device on Windows. A missing sound server only loses the sound,
    /// silently: its complaints would bury the instructions on the terminal.
    pub fn play_wav(wav: &[u8]) {
        os::play_wav(wav)
    }
}

pub mod process {
    //! Other programs running on this machine.
    use std::io;

    use super::os;

    /// Whether a process of the program `name` runs, under any account: its executable's name
    /// without the extension, of letters, digits, '-' and '_' ("vrserver" is vrserver.exe on
    /// Windows, in any case). Linux reads /proc, Windows takes a Toolhelp snapshot; neither
    /// starts a child process. Linux keeps the first 15 bytes of a process's name, so a longer
    /// `name` is compared by those.
    pub fn running(name: &str) -> io::Result<bool> {
        check_name(name)?;
        os::process_running(name)
    }

    fn check_name(name: &str) -> io::Result<()> {
        if name.is_empty()
            || !name
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("{name:?} is not a plain program name"),
            ));
        }
        Ok(())
    }

    /// Makes the process `command` starts end when this one does, however it ends. On Linux it
    /// gets SIGTERM when the thread that starts it ends: start it from the main thread. On
    /// Windows the whole of this process joins a job object (once), and with it everything it
    /// starts from then on; the job ends them all when this process ends, or at once when one of
    /// them crashes, instead of after Windows Error Reporting has looked at it.
    pub fn end_with_this_process(command: &mut std::process::Command) -> io::Result<()> {
        os::end_with_this_process(command)
    }

    /// Shows the file at `path` selected in a file manager window (Explorer on Windows); false
    /// where there is none to ask (Linux, from a command-line tool).
    pub fn show_file(path: &std::path::Path) -> bool {
        os::show_file(path)
    }

    /// Whether this process has an administrator's rights: an elevated token on Windows, root on
    /// Linux.
    pub fn elevated() -> bool {
        os::elevated()
    }

    /// Runs this program again with `args` (plain words: letters, digits and '-') as an
    /// administrator, Windows asking the user first, and waits for it: its exit code.
    /// PermissionDenied when the user says no; Unsupported on Linux.
    pub fn run_elevated(args: &[&str]) -> io::Result<i32> {
        if !args
            .iter()
            .all(|a| !a.is_empty() && a.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-'))
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("{args:?} are not plain words"),
            ));
        }
        os::run_elevated(args)
    }

    /// Tells the person `text` from a program that has no console to print it in: a message box
    /// titled `title` on Windows, standard error on Linux. Returns once it is dismissed.
    pub fn alert(title: &str, text: &str) {
        os::alert(title, text)
    }

    /// Starts the program `command` runs without a console window of its own (Windows); on
    /// Linux nothing changes.
    pub fn without_window(command: &mut std::process::Command) {
        os::without_window(command)
    }
}

/// A shared-memory name unique to a test; the lock file kept for it is removed when dropped, so
/// declare it before the segment it names.
#[cfg(test)]
pub(crate) struct TestShmName(pub String);

#[cfg(test)]
impl std::ops::Deref for TestShmName {
    type Target = str;
    fn deref(&self) -> &str {
        &self.0
    }
}

#[cfg(test)]
impl Drop for TestShmName {
    fn drop(&mut self) {
        #[cfg(unix)]
        os::remove_test_lock(&self.0);
    }
}

#[cfg(test)]
mod tests {
    use super::fs;
    use super::ipc::{Connection, Listener};
    use std::io::{BufRead, BufReader, Read, Write};

    fn endpoint(tag: &str) -> (crate::socket_dir::SocketDir, std::path::PathBuf) {
        let dir = crate::socket_dir::SocketDir::new();
        let path = dir.path().join(format!("{tag}.sock"));
        (dir, path)
    }

    /// Linux holds 107 bytes of socket path. A longer one is refused with its length before a
    /// connection is tried; a path with a NUL byte keeps its own error.
    #[cfg(unix)]
    #[test]
    fn a_socket_path_longer_than_linux_holds_is_named_before_connecting() {
        use super::ipc::{path_too_long, PathTooLong};
        use std::io::ErrorKind;
        use std::os::unix::ffi::OsStrExt;
        use std::path::Path;

        let connect = |path: &Path| {
            let until = std::time::Instant::now() + std::time::Duration::from_secs(5);
            Connection::connect_until(path, until).err().unwrap()
        };
        for socket in [
            format!("/{}/control.sock", "x".repeat(93)),
            format!("/{}x/control.sock", "é".repeat(46)),
        ] {
            assert_eq!(socket.len(), 107);
            assert_eq!(path_too_long(Path::new(&socket)), None);
            // the longest path that fits fails as any path nobody listens at does
            assert_eq!(connect(Path::new(&socket)).kind(), ErrorKind::NotFound);
        }
        for socket in [
            format!("/{}/control.sock", "x".repeat(94)),
            format!("/{}/control.sock", "é".repeat(47)),
        ] {
            assert_eq!(socket.len(), 108);
            let long = PathTooLong {
                path: Path::new(&socket).to_owned(),
                bytes: 108,
                limit: 107,
            };
            assert_eq!(path_too_long(Path::new(&socket)), Some(long.clone()));
            let error = connect(Path::new(&socket));
            assert_eq!(error.kind(), ErrorKind::InvalidInput);
            assert_eq!(
                error
                    .get_ref()
                    .and_then(|e| e.downcast_ref::<PathTooLong>()),
                Some(&long)
            );
            assert_eq!(
                error.to_string(),
                format!("control socket path is too long (108 bytes; limit 107 bytes). The path is {socket}")
            );
            assert!(!error.to_string().contains("XDG_RUNTIME_DIR"));
        }
        let nul = Path::new(std::ffi::OsStr::from_bytes(b"/tmp/a\0b/control.sock"));
        let error = connect(nul);
        assert_eq!(error.kind(), ErrorKind::InvalidInput);
        assert_eq!(error.to_string(), "invalid control socket path");
    }

    #[test]
    fn a_bare_filename_belongs_to_the_current_directory() {
        use std::path::Path;
        assert_eq!(fs::parent_dir(Path::new("capture.rec")), Path::new("."));
        assert_eq!(
            fs::parent_dir(Path::new("room/capture.rec")),
            Path::new("room")
        );
    }

    #[test]
    fn a_connection_carries_a_line_each_way() {
        let (_fixture, path) = endpoint("line");
        assert_eq!(
            Connection::connect(&path).err().map(|e| e.kind()),
            Some(std::io::ErrorKind::NotFound)
        );
        let mut listener = Listener::bind(&path).unwrap();
        let server = std::thread::spawn(move || {
            let conn = listener.accept(true).unwrap();
            let mut reader = BufReader::new(conn);
            let mut line = String::new();
            reader.read_line(&mut line).unwrap();
            reader
                .get_mut()
                .write_all(format!("ok {line}").as_bytes())
                .unwrap();
            // the next client is accepted too
            listener.accept(true).unwrap();
        });
        let mut client = Connection::connect(&path).unwrap();
        client
            .set_timeout(Some(std::time::Duration::from_secs(5)))
            .unwrap();
        client.write_all(b"status\n").unwrap();
        let mut reply = String::new();
        BufReader::new(client).read_line(&mut reply).unwrap();
        assert_eq!(reply, "ok status\n");
        drop(Connection::connect(&path).unwrap());
        server.join().unwrap();
    }

    #[test]
    fn a_silent_listener_times_a_read_out_and_a_second_listener_is_refused() {
        let (_fixture, path) = endpoint("timeout");
        let mut listener = Listener::bind(&path).unwrap();
        let mut client = Connection::connect(&path).unwrap();
        let _server = listener.accept(true).unwrap();
        client
            .set_timeout(Some(std::time::Duration::from_millis(50)))
            .unwrap();
        let started = std::time::Instant::now();
        let err = client.read(&mut [0u8; 8]).unwrap_err();
        assert!(
            matches!(
                err.kind(),
                std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
            ),
            "{err:?}"
        );
        assert!(started.elapsed() < std::time::Duration::from_secs(2));
        // nothing else pending
        assert_eq!(
            listener.accept(false).err().map(|e| e.kind()),
            Some(std::io::ErrorKind::WouldBlock)
        );
        // (on Linux, finding out that someone listens leaves it an empty connection)
        assert!(Listener::bind(&path).is_err(), "one listener per endpoint");
    }

    #[test]
    fn the_listener_keeps_serving_after_clients_vanish() {
        let (_fixture, path) = endpoint("vanish");
        let mut listener = Listener::bind(&path).unwrap();
        let server = std::thread::spawn(move || loop {
            // clients that came and went read as an immediate end of stream
            let mut conn = listener.accept(true).unwrap();
            let mut byte = [0u8; 1];
            if conn.read(&mut byte).unwrap() == 1 {
                conn.write_all(&byte).unwrap();
                return;
            }
        });
        for _ in 0..200 {
            drop(Connection::connect(&path).unwrap());
        }
        let mut client = Connection::connect(&path).unwrap();
        client
            .set_timeout(Some(std::time::Duration::from_secs(5)))
            .unwrap();
        client.write_all(b"x").unwrap();
        let mut byte = [0u8; 1];
        client.read_exact(&mut byte).unwrap();
        assert_eq!(&byte, b"x");
        server.join().unwrap();
    }

    /// Another account could create the daemon's pipe first (pipe names are global): a client
    /// refuses to talk to it. Owning a pipe as another account needs a group that may own
    /// objects, which an elevated administrator has; other tokens skip the test.
    #[cfg(windows)]
    #[test]
    fn a_client_refuses_a_pipe_another_account_owns() {
        use std::os::windows::ffi::OsStrExt;
        use windows_sys::Win32::Foundation::{CloseHandle, LocalFree, INVALID_HANDLE_VALUE};
        use windows_sys::Win32::Security::Authorization::ConvertStringSecurityDescriptorToSecurityDescriptorW;
        use windows_sys::Win32::Security::SECURITY_ATTRIBUTES;
        use windows_sys::Win32::Storage::FileSystem::PIPE_ACCESS_DUPLEX;
        use windows_sys::Win32::System::Pipes::{CreateNamedPipeW, PIPE_TYPE_BYTE};

        let (_fixture, path) = endpoint("squat");
        let mut name =
            super::pipe_name(&path.as_os_str().encode_wide().collect::<Vec<u16>>()).unwrap();
        name.push(0);
        // owned by the administrators group, open to everyone
        let sddl: Vec<u16> = std::ffi::OsStr::new("O:BAD:(A;;GA;;;WD)")
            .encode_wide()
            .chain([0])
            .collect();
        // SAFETY: NUL-terminated strings, valid out-pointers; everything is freed below.
        unsafe {
            let mut descriptor = std::ptr::null_mut();
            assert_ne!(
                ConvertStringSecurityDescriptorToSecurityDescriptorW(
                    sddl.as_ptr(),
                    1,
                    &mut descriptor,
                    std::ptr::null_mut()
                ),
                0
            );
            let attributes = SECURITY_ATTRIBUTES {
                nLength: std::mem::size_of::<SECURITY_ATTRIBUTES>() as u32,
                lpSecurityDescriptor: descriptor,
                bInheritHandle: 0,
            };
            let squat = CreateNamedPipeW(
                name.as_ptr(),
                PIPE_ACCESS_DUPLEX,
                PIPE_TYPE_BYTE,
                1,
                512,
                512,
                0,
                &attributes,
            );
            LocalFree(descriptor);
            if squat == INVALID_HANDLE_VALUE {
                let e = std::io::Error::last_os_error();
                // ERROR_INVALID_OWNER: this token may not name the administrators as owner
                assert_eq!(e.raw_os_error(), Some(1307), "{e}");
                eprintln!("skipped: needs an elevated administrator token");
                return;
            }
            let refused = Connection::connect(&path).err().map(|e| e.kind());
            CloseHandle(squat);
            assert_eq!(refused, Some(std::io::ErrorKind::PermissionDenied));
        }
    }

    #[test]
    fn the_daemon_lock_is_exclusive_until_released() {
        let (_fixture, endpoint) = endpoint("lock");
        let path = endpoint.with_file_name("cv1touchd.lock");
        let first = super::ipc::lock_exclusive(&path).unwrap();
        assert!(super::ipc::lock_exclusive(&path).is_err());
        drop(first);
        drop(super::ipc::lock_exclusive(&path).unwrap());
    }

    /// Holds a forked copy of this process's descriptors, with no `exec` and no Rust destructors,
    /// across `check`. The child only writes, reads and `_exit`s.
    #[cfg(unix)]
    fn while_a_child_holds_the_descriptors(check: impl FnOnce()) {
        use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
        use std::os::unix::process::CommandExt;
        use std::process::Command;

        let mut copied = [0; 2];
        let mut release = [0; 2];
        // SAFETY: pipe2 writes two fresh descriptors into the array.
        assert_eq!(
            unsafe { libc::pipe2(copied.as_mut_ptr(), libc::O_CLOEXEC) },
            0
        );
        assert_eq!(
            unsafe { libc::pipe2(release.as_mut_ptr(), libc::O_CLOEXEC) },
            0
        );
        // SAFETY: each descriptor came from pipe2 and is owned here.
        let copied_read = unsafe { OwnedFd::from_raw_fd(copied[0]) };
        let copied_write = unsafe { OwnedFd::from_raw_fd(copied[1]) };
        let release_read = unsafe { OwnedFd::from_raw_fd(release[0]) };
        let release_write = unsafe { OwnedFd::from_raw_fd(release[1]) };
        let copied_write_fd = copied_write.as_raw_fd();
        let release_read_fd = release_read.as_raw_fd();

        let child = std::thread::spawn(move || {
            let mut command = Command::new("true");
            // SAFETY: pre_exec runs between fork and exec. The child only calls prctl, write,
            // read and _exit, which are async-signal-safe, then _exit. It does not allocate, drop,
            // or touch the test harness, so it cannot release the parent's lock.
            unsafe {
                command.pre_exec(move || {
                    if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGKILL) == -1 {
                        libc::_exit(1);
                    }
                    let one = [1u8];
                    if libc::write(copied_write_fd, one.as_ptr() as *const libc::c_void, 1) != 1 {
                        libc::_exit(1);
                    }
                    let mut done = [0u8; 1];
                    loop {
                        let n =
                            libc::read(release_read_fd, done.as_mut_ptr() as *mut libc::c_void, 1);
                        if n >= 0 || *libc::__errno_location() != libc::EINTR {
                            break;
                        }
                    }
                    libc::_exit(0);
                });
            }
            command.status().unwrap();
        });

        let mut ready = libc::pollfd {
            fd: copied_read.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        };
        let polled = loop {
            // SAFETY: one valid pollfd; the timeout is five seconds.
            let n = unsafe { libc::poll(&mut ready, 1, 5_000) };
            if n < 0 && std::io::Error::last_os_error().kind() == std::io::ErrorKind::Interrupted {
                continue;
            }
            break n;
        };
        assert_eq!(
            polled, 1,
            "the child did not signal that it holds the descriptors"
        );
        let mut byte = [0u8; 1];
        // SAFETY: the pipe is readable and the buffer is one byte.
        assert_eq!(
            unsafe {
                libc::read(
                    copied_read.as_raw_fd(),
                    byte.as_mut_ptr() as *mut libc::c_void,
                    1,
                )
            },
            1
        );

        struct Release(OwnedFd);
        impl Drop for Release {
            fn drop(&mut self) {
                let one = [1u8];
                // SAFETY: the write end stays open until the child has been told to exit.
                unsafe {
                    libc::write(self.0.as_raw_fd(), one.as_ptr() as *const libc::c_void, 1);
                }
            }
        }
        {
            let _release = Release(release_write);
            let _held_until_the_child_exits = (copied_write, release_read);
            check();
        }
        child.join().unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn a_dropped_lock_is_taken_at_once_while_a_child_holds_its_descriptor() {
        let (_fixture, endpoint) = endpoint("lock-release");
        let path = endpoint.with_file_name("cv1touchd.lock");
        let held = super::ipc::lock_exclusive(&path).unwrap();
        while_a_child_holds_the_descriptors(|| {
            drop(held);
            drop(super::ipc::lock_exclusive(&path).unwrap());
        });
    }

    #[cfg(unix)]
    #[test]
    fn a_dropped_segment_is_created_at_once_while_a_child_holds_its_ownership_lock() {
        let name = segment_name("release");
        let owner = OwnedSegment::create(&name, 64).unwrap();
        while_a_child_holds_the_descriptors(|| {
            drop(owner);
            drop(OwnedSegment::create(&name, 64).unwrap());
        });
    }

    #[cfg(unix)]
    #[test]
    fn a_dropped_listener_is_bound_again_at_once_while_a_child_holds_it() {
        let (_fixture, path) = endpoint("listener-release");
        let listener = Listener::bind_private(&path).unwrap();
        while_a_child_holds_the_descriptors(|| {
            drop(listener);
            drop(Listener::bind_private(&path).unwrap());
        });
    }

    #[cfg(windows)]
    #[test]
    fn an_ordinary_reader_does_not_own_the_supervisor_lock() {
        let (_fixture, endpoint) = endpoint("reader-lock");
        let path = endpoint.with_file_name("logs.lock");
        std::fs::write(&path, b"").unwrap();
        let reader = std::fs::File::open(&path).unwrap();
        let held = super::ipc::lock_exclusive(&path).expect("a reader is not a supervisor");
        let next = super::ipc::lock_exclusive(&path).unwrap_err();
        assert_eq!(next.kind(), std::io::ErrorKind::WouldBlock);
        drop(held);
        drop(super::ipc::lock_exclusive(&path).unwrap());
        drop(reader);
    }

    #[cfg(windows)]
    #[test]
    fn an_open_sharing_failure_is_not_lock_contention() {
        use std::os::windows::fs::OpenOptionsExt;
        let (_fixture, endpoint) = endpoint("sharing-lock");
        let path = endpoint.with_file_name("logs.lock");
        std::fs::write(&path, b"").unwrap();
        let reader = std::fs::File::options()
            .read(true)
            .share_mode(0)
            .open(&path)
            .unwrap();
        let error = super::ipc::lock_exclusive(&path).unwrap_err();
        assert_ne!(error.kind(), std::io::ErrorKind::WouldBlock);
        drop(reader);
    }

    use super::shm::{OpenError, OpenedSegment, OwnedSegment};
    use std::sync::atomic::{AtomicU32, Ordering};

    fn segment_name(tag: &str) -> crate::platform::TestShmName {
        crate::platform::TestShmName(format!("/cv1t-platform-{tag}-{}", std::process::id()))
    }

    /// Input fed through a channel: a read blocks until something is sent, and ends when the
    /// sender is dropped. `reads` counts the reads begun.
    struct Fed(
        std::sync::mpsc::Receiver<Vec<u8>>,
        Vec<u8>,
        std::sync::Arc<AtomicU32>,
    );

    impl Fed {
        fn new(from: std::sync::mpsc::Receiver<Vec<u8>>) -> (Fed, std::sync::Arc<AtomicU32>) {
            let reads = std::sync::Arc::new(AtomicU32::new(0));
            (Fed(from, Vec::new(), reads.clone()), reads)
        }
    }

    impl std::io::Read for Fed {
        fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
            self.2.fetch_add(1, Ordering::SeqCst);
            if self.1.is_empty() {
                match self.0.recv() {
                    Ok(bytes) => self.1 = bytes,
                    Err(_) => return Ok(0),
                }
            }
            let n = buf.len().min(self.1.len());
            buf[..n].copy_from_slice(&self.1[..n]);
            self.1.drain(..n);
            Ok(n)
        }
    }

    #[test]
    fn typed_lines_arrive_as_they_come_and_waiting_for_one_ends() {
        use super::console::{Line, Lines};
        use std::time::Duration;
        let (tx, rx) = std::sync::mpsc::channel();
        let (fed, reads) = Fed::new(rx);
        let lines = Lines::spawn(std::io::BufReader::new(fed), false);
        assert_eq!(lines.next(Duration::from_millis(20)), Line::NotYet);
        tx.send(b"half a ".to_vec()).unwrap();
        assert_eq!(
            lines.next(Duration::from_millis(20)),
            Line::NotYet,
            "no Enter yet"
        );
        tx.send(b"line\ntyped ahead\n".to_vec()).unwrap();
        assert_eq!(
            lines.next(Duration::from_secs(5)),
            Line::Typed("half a line\n".into())
        );
        // the second line was read with the first and is queued without any I/O: once the
        // reader has begun a third read, both lines are queued
        assert!(within_five_seconds(|| reads.load(Ordering::SeqCst) == 3));
        lines.discard();
        assert_eq!(lines.next(Duration::from_millis(20)), Line::NotYet);
        drop(tx);
        assert_eq!(lines.next(Duration::from_secs(5)), Line::Closed);
        assert_eq!(lines.next(Duration::from_millis(20)), Line::Closed);
    }

    /// Waits up to five seconds for `done`; whether it came.
    fn within_five_seconds(done: impl Fn() -> bool) -> bool {
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while !done() {
            if std::time::Instant::now() > deadline {
                return false;
            }
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        true
    }

    /// An empty read is an end of input: Ctrl+D at a terminal, which ends that read only; the
    /// end of a pipe or a file, which ends them all.
    #[test]
    fn at_a_terminal_typing_goes_on_after_an_end_of_input() {
        use super::console::{Line, Lines};
        use std::time::Duration;
        for terminal in [true, false] {
            let (tx, rx) = std::sync::mpsc::channel();
            let (fed, reads) = Fed::new(rx);
            let lines = Lines::spawn(std::io::BufReader::new(fed), terminal);
            tx.send(Vec::new()).unwrap();
            assert_eq!(lines.next(Duration::from_secs(5)), Line::Closed);
            let _ = tx.send(b"hello\n".to_vec());
            let next = lines.next(Duration::from_secs(5));
            if !terminal {
                assert_eq!(next, Line::Closed);
                continue;
            }
            assert_eq!(next, Line::Typed("hello\n".into()));
            // the reader waits in its third read; an end of input it reports is then dropped as
            // typed ahead, which lets it read on
            assert!(within_five_seconds(|| reads.load(Ordering::SeqCst) == 3));
            tx.send(Vec::new()).unwrap();
            assert!(within_five_seconds(|| {
                lines.discard();
                reads.load(Ordering::SeqCst) == 4
            }));
            tx.send(b"again\n".to_vec()).unwrap();
            assert_eq!(
                lines.next(Duration::from_secs(5)),
                Line::Typed("again\n".into())
            );
        }
    }

    /// In a process of its own, with a console of its own: keys typed without Enter while the
    /// reader waits for a line are dropped with the rest, so the next line holds only what is
    /// typed after.
    #[cfg(windows)]
    #[test]
    fn an_unfinished_line_at_a_console_is_discarded() {
        use super::console::{self, Line};
        use std::os::windows::io::IntoRawHandle;
        use std::time::Duration;
        use windows_sys::Win32::System::Console::{
            AllocConsole, FreeConsole, GetConsoleScreenBufferInfo, GetNumberOfConsoleInputEvents,
            SetStdHandle, WriteConsoleInputW, WriteConsoleW, CONSOLE_SCREEN_BUFFER_INFO,
            INPUT_RECORD, KEY_EVENT, STD_INPUT_HANDLE,
        };
        const CHILD: &str = "CV1TOUCH_TEST_CONSOLE";
        if std::env::var_os(CHILD).is_none() {
            let output = std::process::Command::new(std::env::current_exe().unwrap())
                .args([
                    "--exact",
                    "platform::tests::an_unfinished_line_at_a_console_is_discarded",
                    "--nocapture",
                ])
                .env(CHILD, "1")
                .output()
                .unwrap();
            assert!(output.status.success(), "{output:?}");
            return;
        }
        // SAFETY: this process's console is its own (it runs only this test).
        unsafe {
            FreeConsole();
            assert_ne!(AllocConsole(), 0, "{}", std::io::Error::last_os_error());
        }
        let input = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open("CONIN$")
            .unwrap()
            .into_raw_handle();
        // SAFETY: an open console input handle, kept for the rest of the process.
        assert_ne!(unsafe { SetStdHandle(STD_INPUT_HANDLE, input) }, 0);
        let screen = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open("CONOUT$")
            .unwrap()
            .into_raw_handle();
        let cursor = || {
            // SAFETY: a plain structure filled in through the open screen buffer handle.
            let mut info: CONSOLE_SCREEN_BUFFER_INFO = unsafe { std::mem::zeroed() };
            assert_ne!(unsafe { GetConsoleScreenBufferInfo(screen, &mut info) }, 0);
            (info.dwCursorPosition.X, info.dwCursorPosition.Y)
        };
        let print = |text: &str| {
            let text: Vec<u16> = text.encode_utf16().collect();
            let mut written = 0;
            // SAFETY: the screen buffer handle and a buffer of the stated length.
            let ok = unsafe {
                WriteConsoleW(
                    screen,
                    text.as_ptr(),
                    text.len() as u32,
                    &mut written,
                    std::ptr::null(),
                )
            };
            assert_ne!(ok, 0);
        };
        // the waiting read has taken every key typed so far
        let taken = || {
            within_five_seconds(|| {
                let mut events = 0;
                // SAFETY: the console input handle and an output count.
                unsafe { GetNumberOfConsoleInputEvents(input, &mut events) };
                events == 0
            })
        };
        let type_keys = |text: &str| {
            let records: Vec<INPUT_RECORD> = text
                .encode_utf16()
                .flat_map(|c| {
                    [1, 0].map(|down| {
                        // SAFETY: a plain record, zeroed and then filled in.
                        let mut record: INPUT_RECORD = unsafe { std::mem::zeroed() };
                        record.EventType = KEY_EVENT as u16;
                        record.Event.KeyEvent.bKeyDown = down;
                        record.Event.KeyEvent.wRepeatCount = 1;
                        // the virtual-key code of a letter is its upper case; Enter's is
                        // its character
                        record.Event.KeyEvent.wVirtualKeyCode =
                            u8::try_from(c).map_or(c, |b| u16::from(b.to_ascii_uppercase()));
                        record.Event.KeyEvent.uChar.UnicodeChar = c;
                        record
                    })
                })
                .collect();
            let mut written = 0;
            // SAFETY: the console input handle and records it copies.
            let ok = unsafe {
                WriteConsoleInputW(input, records.as_ptr(), records.len() as u32, &mut written)
            };
            assert_ne!(ok, 0, "{}", std::io::Error::last_os_error());
        };
        // the reader starts, and waits in a read for a line; the tool goes on printing
        assert_eq!(console::next_line(Duration::from_millis(200)), Line::NotYet);
        print("a capture's output\r\nand more\r\n");
        let before = cursor();
        type_keys("q");
        assert!(taken());
        console::discard_typed_ahead();
        assert!(taken());
        // the line is cleared where it was typed, and the cursor stays there
        assert_eq!(cursor(), before);
        type_keys("y\r");
        match console::next_line(Duration::from_secs(5)) {
            Line::Typed(line) => assert_eq!(line.trim_end(), "y"),
            other => panic!("{other:?}"),
        }
    }

    /// In a process of its own: the redirect moves the whole process's output, and the test
    /// harness prints from other threads.
    #[test]
    fn output_goes_to_a_file_until_the_redirect_ends() {
        use std::io::Write;
        const CHILD: &str = "CV1TOUCH_TEST_REDIRECT";
        let Some(path) = std::env::var_os(CHILD) else {
            let tmp = tempfile::tempdir().unwrap();
            let dir = tmp.path();
            let path = dir.join("log");
            let output = std::process::Command::new(std::env::current_exe().unwrap())
                .args([
                    "--exact",
                    "platform::tests::output_goes_to_a_file_until_the_redirect_ends",
                    "--nocapture",
                ])
                .env(CHILD, &path)
                .output()
                .unwrap();
            assert!(output.status.success(), "{output:?}");
            assert_eq!(std::fs::read_to_string(&path).unwrap(), "to the log\n");
            std::fs::remove_dir_all(dir).unwrap();
            return;
        };
        let log = super::fs::append_private(std::path::Path::new(&path)).unwrap();
        let redirect = super::console::redirect_output(&log).unwrap();
        std::io::stdout().write_all(b"to the log\n").unwrap();
        drop(redirect);
        std::io::stdout()
            .write_all(b"back on the terminal\n")
            .unwrap();
    }

    /// A process that sleeps for half a minute, its output nowhere.
    fn sleeper() -> std::process::Command {
        use std::process::{Command, Stdio};
        #[cfg(unix)]
        let mut c = {
            let mut c = Command::new("sleep");
            c.arg("30");
            c
        };
        #[cfg(windows)]
        let mut c = {
            let mut c = Command::new("ping");
            c.args(["-n", "30", "127.0.0.1"]);
            c
        };
        c.stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        c
    }

    #[cfg(unix)]
    fn alive(pid: u32) -> bool {
        // the state follows the name in parentheses; Z is a process that has ended
        std::fs::read_to_string(format!("/proc/{pid}/stat")).is_ok_and(|stat| {
            stat.rsplit_once(')')
                .is_some_and(|(_, rest)| !rest.trim_start().starts_with('Z'))
        })
    }

    #[cfg(windows)]
    fn alive(pid: u32) -> bool {
        use windows_sys::Win32::Foundation::{CloseHandle, WAIT_TIMEOUT};
        use windows_sys::Win32::System::Threading::{
            OpenProcess, WaitForSingleObject, PROCESS_SYNCHRONIZE,
        };
        // SAFETY: a handle opened for waiting, closed after a wait that does not block.
        unsafe {
            let h = OpenProcess(PROCESS_SYNCHRONIZE, 0, pid);
            if h.is_null() {
                return false;
            }
            let running = WaitForSingleObject(h, 0) == WAIT_TIMEOUT;
            CloseHandle(h);
            running
        }
    }

    /// In a process of its own, which starts two sleepers and ends: the one started after
    /// `end_with_this_process` ends with it, the one started before keeps running. The pids come
    /// back through a file: a pipe would stay open while either sleeper holds it.
    #[test]
    fn a_process_started_to_end_with_this_one_does() {
        use super::process;
        const CHILD: &str = "CV1TOUCH_TEST_END_WITH";
        let Some(pids) = std::env::var_os(CHILD) else {
            let tmp = tempfile::tempdir().unwrap();
            let pids = tmp.path().join("pids");
            let status = std::process::Command::new(std::env::current_exe().unwrap())
                .args([
                    "--exact",
                    "platform::tests::a_process_started_to_end_with_this_one_does",
                ])
                .env(CHILD, &pids)
                .stdin(std::process::Stdio::null())
                .stdout(std::process::Stdio::null())
                .stderr(std::process::Stdio::null())
                .status()
                .unwrap();
            assert!(status.success());
            let text = std::fs::read_to_string(&pids).unwrap();
            std::fs::remove_file(&pids).unwrap();
            let pid = |what: &str| -> u32 {
                text.lines()
                    .find_map(|l| l.strip_prefix(what)?.trim().parse().ok())
                    .unwrap_or_else(|| panic!("no {what} in {text}"))
            };
            let (kept, ended) = (pid("kept"), pid("ended"));
            let gone = within_five_seconds(|| !alive(ended));
            let kept_alive = alive(kept);
            #[cfg(unix)]
            // SAFETY: signalling a process this test started.
            unsafe {
                libc::kill(kept as i32, libc::SIGKILL);
            }
            #[cfg(windows)]
            let _ = std::process::Command::new("taskkill")
                .args(["/F", "/PID", &kept.to_string()])
                .output();
            assert!(gone, "the process tied to its starter outlived it");
            assert!(kept_alive, "the untied process ended too");
            return;
        };
        // this process ends before either: what happens to them then is the test
        let kept = sleeper().spawn().unwrap().id();
        let mut tied = sleeper();
        process::end_with_this_process(&mut tied).unwrap();
        let ended = tied.spawn().unwrap().id();
        std::fs::write(pids, format!("kept {kept}\nended {ended}\n")).unwrap();
    }

    #[test]
    fn finds_a_thread_of_ours_by_its_name() {
        use super::system;
        let (tx, rx) = std::sync::mpsc::channel();
        let (stop_tx, stop_rx) = std::sync::mpsc::channel::<()>();
        let t = std::thread::Builder::new()
            .name("cv1t-findme".into())
            .spawn(move || {
                tx.send(system::current_thread()).unwrap();
                stop_rx.recv().ok();
            })
            .unwrap();
        let tid = rx.recv().unwrap();
        assert_eq!(system::thread_named("cv1t-findme"), Some(tid));
        assert_eq!(system::thread_named("cv1t-nobody"), None);
        stop_tx.send(()).unwrap();
        t.join().unwrap();
    }

    #[test]
    fn a_thread_keeps_to_the_cpus_it_is_given() {
        use super::system;
        std::thread::spawn(|| {
            let me = system::current_thread();
            let allowed = system::allowed_cpus(me).unwrap();
            assert!(!allowed.is_empty());
            system::set_cpus(me, &allowed[..1]).unwrap();
            assert_eq!(system::allowed_cpus(me).unwrap(), allowed[..1]);
        })
        .join()
        .unwrap();
    }

    #[test]
    fn the_system_gives_random_bits() {
        use super::system;
        let (a, b) = (system::random_u64().unwrap(), system::random_u64().unwrap());
        assert_ne!(a, b);
    }

    /// The kernel's release on Linux; on Windows a build and update number read from the
    /// registry, and the feature update's name.
    #[test]
    fn the_system_describes_itself() {
        let description = super::system::description();
        if cfg!(windows) {
            let build = description
                .split_once("(build ")
                .and_then(|(_, rest)| rest.strip_suffix(')'))
                .unwrap_or_else(|| panic!("{description}"));
            let (number, update) = build.split_once('.').unwrap();
            assert!(
                number.parse::<u32>().is_ok_and(|n| n >= 10_000),
                "{description}"
            );
            assert!(update.parse::<u32>().is_ok(), "{description}");
            assert!(!description.contains("  "), "{description}");
        } else {
            let release = std::fs::read_to_string("/proc/sys/kernel/osrelease").unwrap();
            assert!(description.contains(release.trim()), "{description}");
        }
    }

    /// Whatever is plugged in (none on a CI runner), the list can be read and holds only the
    /// vendor's devices' entries: on Linux each device before its interfaces, on Windows by ID.
    #[test]
    fn the_usb_devices_of_a_vendor_can_be_listed() {
        let nodes = super::usb::devices(0x2833).unwrap();
        let key = |id: &str| {
            if cfg!(windows) {
                (id.to_string(), String::new())
            } else {
                let (device, interface) = id.split_once(':').unwrap_or((id, ""));
                (device.to_string(), interface.to_string())
            }
        };
        assert!(nodes.windows(2).all(|w| key(&w[0].id) <= key(&w[1].id)));
        if cfg!(windows) {
            assert!(nodes
                .iter()
                .all(|n| n.id.to_uppercase().contains("VID_2833")));
        }
    }

    /// Gives a spare USB device Windows' WinUSB, reads its interface back, and takes the driver
    /// off again, which hands it back to the driver it had. Run as an administrator with the
    /// device's vendor and instance ID: CV1TOUCH_TEST_WINUSB_DEVICE=46F4,USB\VID_46F4&PID_0001\...
    /// cargo test -- --ignored winusb
    #[cfg(windows)]
    #[test]
    #[ignore = "needs an administrator and a spare USB device"]
    fn winusb_is_given_and_taken_off() {
        use super::usb;
        let spec = std::env::var("CV1TOUCH_TEST_WINUSB_DEVICE").unwrap();
        let (vendor, id) = spec.split_once(',').unwrap();
        let vendor = u16::from_str_radix(vendor, 16).unwrap();
        let driver = || {
            usb::devices(vendor)
                .unwrap()
                .into_iter()
                .find(|n| n.id.eq_ignore_ascii_case(id))
                .unwrap()
                .driver
        };
        let before = driver();
        assert!(!before
            .as_deref()
            .is_some_and(|d| d.eq_ignore_ascii_case("WinUSB")));
        assert!(super::process::elevated());
        assert!(!usb::use_winusb(id).unwrap(), "a restart was asked for");
        assert!(driver().is_some_and(|d| d.eq_ignore_ascii_case("WinUSB")));
        assert!(usb::set_up_by_us(id));
        assert!(!usb::remove_driver(id).unwrap(), "a restart was asked for");
        assert_eq!(driver(), before);
        assert!(!usb::set_up_by_us(id));
    }

    /// Under cargo the console is shared with cargo and the shell (Linux has no console that
    /// closes); only a program started on its own, as `run_elevated` does, is alone at one.
    #[test]
    fn the_console_is_shared_under_cargo() {
        assert!(!super::console::closes_with_us());
    }

    /// In a process of its own, with a console of its own, as a program started from Explorer
    /// or by `run_elevated` has: that console closes with it.
    #[cfg(windows)]
    #[test]
    fn the_console_closes_with_a_program_alone_at_it() {
        use windows_sys::Win32::System::Console::{AllocConsole, FreeConsole};
        const CHILD: &str = "CV1TOUCH_TEST_OWN_CONSOLE";
        if std::env::var_os(CHILD).is_none() {
            let output = std::process::Command::new(std::env::current_exe().unwrap())
                .args([
                    "--exact",
                    "platform::tests::the_console_closes_with_a_program_alone_at_it",
                    "--nocapture",
                ])
                .env(CHILD, "1")
                .output()
                .unwrap();
            assert!(output.status.success(), "{output:?}");
            return;
        }
        // SAFETY: this process's console is its own (it runs only this test).
        unsafe {
            FreeConsole();
            assert_ne!(AllocConsole(), 0, "{}", std::io::Error::last_os_error());
        }
        assert!(super::console::closes_with_us());
    }

    #[test]
    fn power_throttling_can_be_turned_off() {
        super::system::opt_out_of_throttling().unwrap();
    }

    /// This test binary's name is longer than Linux keeps (cv1touch-<hash>), and has .exe on
    /// Windows.
    #[test]
    fn a_running_program_is_found_by_name() {
        use super::process;
        let exe = std::env::current_exe().unwrap();
        let name = exe.file_stem().unwrap().to_str().unwrap();
        assert!(name.len() > 15, "{name}");
        let running = process::running;
        assert!(running(name).unwrap());
        assert!(running(&name.to_uppercase()).unwrap() == cfg!(windows));
        assert!(!running("cv1touch-not-a-program").unwrap());
        // a name, not an option
        assert!(!running("-cv1touch-not-a-program").unwrap());
        assert!(running("vrserver|init").is_err());
        assert!(running("").is_err());
    }

    /// On Windows a real-time request takes no privileges: the thread runs time-critical.
    #[cfg(windows)]
    #[test]
    fn a_realtime_thread_runs_time_critical() {
        use super::system;
        use windows_sys::Win32::System::Threading::{
            GetCurrentThread, GetThreadPriority, THREAD_PRIORITY_TIME_CRITICAL,
        };
        std::thread::spawn(|| {
            let how = system::make_high_priority(system::current_thread(), -15).unwrap();
            assert_eq!(how, "time-critical priority");
            // SAFETY: the calling thread's pseudo-handle.
            assert_eq!(
                unsafe { GetThreadPriority(GetCurrentThread()) },
                THREAD_PRIORITY_TIME_CRITICAL
            );
            assert!(system::make_high_priority(system::current_thread(), -21).is_err());
            assert_eq!(
                system::make_high_priority(system::current_thread(), -10).unwrap(),
                "highest priority"
            );
        })
        .join()
        .unwrap();
    }

    #[test]
    fn the_clock_converts_counter_ticks_exactly_and_moves_forward() {
        assert_eq!(super::ticks_to_ns(10_000_000, 10_000_000), 1_000_000_000);
        // a month of uptime at 10 MHz, which overflows a naive ticks * 1e9 in u64
        let month = 30 * 24 * 3600 * 10_000_000u64;
        assert_eq!(
            super::ticks_to_ns(month, 10_000_000),
            30 * 24 * 3600 * 1_000_000_000
        );
        assert_eq!(super::ticks_to_ns(3, 3_000_000_000), 1);
        let (a, b) = (super::now_ns(), super::now_ns());
        assert!(a > 0 && b >= a);
    }

    fn env(vars: &[(&str, &str)]) -> impl Fn(&str) -> Option<std::ffi::OsString> {
        let vars: std::collections::HashMap<String, String> = vars
            .iter()
            .map(|(k, v)| (k.to_string(), v.to_string()))
            .collect();
        move |name| vars.get(name).map(Into::into)
    }

    #[cfg(unix)]
    #[test]
    fn linux_directories_follow_xdg_and_fall_back_under_home() {
        use super::dirs::{resolve, Dirs};
        use std::path::PathBuf;
        let home = env(&[("HOME", "/home/u")]);
        assert_eq!(
            resolve(&home),
            Dirs {
                config_home: PathBuf::from("/home/u/.config"),
                config: PathBuf::from("/home/u/.config/cv1touch"),
                state: PathBuf::from("/home/u/.local/state/cv1touch"),
                data: PathBuf::from("/home/u/.local/share/cv1touch"),
            }
        );
        let xdg = env(&[
            ("HOME", "/home/u"),
            ("XDG_CONFIG_HOME", "/c"),
            ("XDG_STATE_HOME", "/s"),
            ("XDG_DATA_HOME", "/d"),
        ]);
        let d = resolve(&xdg);
        assert_eq!(
            (d.config_home, d.config, d.state, d.data),
            (
                PathBuf::from("/c"),
                PathBuf::from("/c/cv1touch"),
                PathBuf::from("/s/cv1touch"),
                PathBuf::from("/d/cv1touch")
            )
        );
        // the specification: an empty or relative value counts as unset
        let odd = env(&[
            ("HOME", "/home/u"),
            ("XDG_CONFIG_HOME", ""),
            ("XDG_STATE_HOME", "relative"),
        ]);
        let d = resolve(&odd);
        assert_eq!(d.config, PathBuf::from("/home/u/.config/cv1touch"));
        assert_eq!(d.state, PathBuf::from("/home/u/.local/state/cv1touch"));
        // no home: relative (the engine agrees: tests/test_config_dir.c)
        assert_eq!(resolve(&env(&[])).config_home, PathBuf::from(".config"));
    }

    /// A report goes where the user looks: the desktop their user directories name when it
    /// exists, else the home directory, never the current directory.
    #[cfg(unix)]
    #[test]
    fn linux_desktop_is_the_named_folder_or_home() {
        use super::dirs::desktop_in;
        let tmp = tempfile::tempdir().unwrap();
        let home = tmp.path().to_str().unwrap();
        let vars = env(&[("HOME", home)]);
        // no user-dirs.dirs
        assert_eq!(desktop_in(&vars), tmp.path());
        let config = tmp.path().join(".config");
        std::fs::create_dir(&config).unwrap();
        let names = |value: &str| {
            let text = format!("# written by xdg-user-dirs-update\nXDG_DESKTOP_DIR=\"{value}\"\n");
            std::fs::write(config.join("user-dirs.dirs"), text).unwrap();
            desktop_in(&vars)
        };
        // named but not there yet
        assert_eq!(names("$HOME/Schreibtisch"), tmp.path());
        std::fs::create_dir(tmp.path().join("Schreibtisch")).unwrap();
        assert_eq!(names("$HOME/Schreibtisch"), tmp.path().join("Schreibtisch"));
        let elsewhere = tempfile::tempdir().unwrap();
        assert_eq!(names(elsewhere.path().to_str().unwrap()), elsewhere.path());
        // a relative value is not one the file may hold, even naming a folder here ("src")
        assert_eq!(names("src"), tmp.path());
        // a special character in the name is written with a backslash before it
        std::fs::create_dir(tmp.path().join("Desk$top")).unwrap();
        assert_eq!(names("$HOME/Desk\\$top"), tmp.path().join("Desk$top"));
    }

    #[cfg(windows)]
    #[test]
    fn windows_directories_live_in_local_app_data() {
        use super::dirs::{resolve, Dirs};
        use std::path::PathBuf;
        let local = env(&[("LOCALAPPDATA", r"C:\Users\a b\AppData\Local")]);
        assert_eq!(
            resolve(&local),
            Dirs {
                config_home: PathBuf::from(r"C:\Users\a b\AppData\Local"),
                config: PathBuf::from(r"C:\Users\a b\AppData\Local\cv1touch"),
                state: PathBuf::from(r"C:\Users\a b\AppData\Local\cv1touch\state"),
                data: PathBuf::from(r"C:\Users\a b\AppData\Local\cv1touch\data"),
            }
        );
        // the control endpoint sits in the configuration directory, as the driver expects
        assert_eq!(super::ipc::runtime_dir(), super::dirs::get().config);
        // unset or relative: the temp directory (the engine agrees: tests/test_config_dir.c)
        for odd in [env(&[]), env(&[("LOCALAPPDATA", r"AppData\Local")])] {
            assert_eq!(resolve(&odd).config_home, std::env::temp_dir());
        }
    }

    #[test]
    fn a_hid_wait_ends_on_a_report_a_waker_or_the_timeout() {
        use super::hid::{Waker, Woke};
        use std::time::{Duration, Instant};
        // reports arrive one per read, as from the HID interfaces: a SOCK_SEQPACKET pair on Linux,
        // a message-mode named pipe on Windows; dropping the sender is the device going away
        let (device, sender) = super::os::fake_hid();
        let (mut device, mut sender) = (super::hid::Device(device), Some(sender));
        let waker = std::sync::Arc::new(Waker::new().unwrap());
        let mut buf = [0u8; 64];

        // a wait on Windows can end up to a timer tick (15.6 ms) before its timeout
        let before = Instant::now();
        assert_eq!(
            device
                .wait(&waker, Some(Duration::from_millis(100)))
                .unwrap(),
            Woke::default()
        );
        assert!(before.elapsed() >= Duration::from_millis(50));
        assert_eq!(device.try_read(&mut buf).unwrap(), None);

        let remote = waker.clone();
        let t = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(50));
            remote.wake();
        });
        let before = Instant::now();
        let woke = device.wait(&waker, Some(Duration::from_secs(5))).unwrap();
        t.join().unwrap();
        assert!(woke.waker && !woke.report, "{woke:?}");
        assert!(before.elapsed() < Duration::from_secs(2));

        super::os::fake_hid_send(sender.as_mut().unwrap(), &[0x0c, 1, 2, 3]);
        super::os::fake_hid_send(sender.as_mut().unwrap(), &[0x0c, 4, 5]);
        let mut got = Vec::new();
        let deadline = Instant::now() + Duration::from_secs(2);
        while got.len() < 2 && Instant::now() < deadline {
            device
                .wait(&waker, Some(Duration::from_millis(100)))
                .unwrap();
            while let Some(n) = device.try_read(&mut buf).unwrap() {
                got.push(buf[..n].to_vec());
            }
        }
        assert_eq!(got, [vec![0x0c, 1, 2, 3], vec![0x0c, 4, 5]]);

        sender = None;
        let deadline = Instant::now() + Duration::from_secs(2);
        let gone = loop {
            device
                .wait(&waker, Some(Duration::from_millis(100)))
                .unwrap();
            match device.try_read(&mut buf) {
                Err(e) => break e,
                Ok(_) => assert!(Instant::now() < deadline, "the unplug went unnoticed"),
            }
        };
        let _ = (gone, sender);
    }

    #[test]
    fn a_shutdown_request_ends_the_wait() {
        use std::time::Duration;
        let requests = super::shutdown::Requests::take().unwrap();
        assert_eq!(requests.wait(Duration::from_millis(20)), None);
        super::os::request_shutdown();
        let why = requests.wait(Duration::from_secs(2));
        assert!(why.is_some_and(|w| w == "signal 15" || w == "Ctrl+Break"));
    }

    #[test]
    fn the_headset_interfaces_are_found_by_path() {
        use super::hid::is_headset_path;
        let radio = r"\\?\hid#vid_2833&pid_0031&mi_01#8&2b1a3c4d&0&0000#{4d1e55b2-f16f-11cf-88cb-001111000030}";
        assert!(is_headset_path(radio, 1));
        assert!(!is_headset_path(radio, 0));
        assert!(is_headset_path(&radio.to_ascii_uppercase(), 1));
        assert!(!is_headset_path(r"\\?\hid#vid_2833&pid_0211&mi_01#...", 1));
    }

    #[test]
    fn a_pipe_is_named_after_its_endpoint_path() {
        let wide = |s: &str| s.encode_utf16().collect::<Vec<u16>>();
        assert_eq!(
            super::pipe_name(&wide(r"C:\Users\a b\AppData\Local\cv1touch\control.sock")),
            Some(wide(
                r"\\.\pipe\cv1touch-C:/Users/a b/AppData/Local/cv1touch/control.sock"
            ))
        );
        let long = format!(r"C:\{}", "x".repeat(250));
        assert_eq!(super::pipe_name(&wide(&long)), None);
    }

    #[test]
    fn a_segment_written_by_its_owner_reads_the_same_elsewhere() {
        let name = segment_name("rw");
        assert!(matches!(
            OpenedSegment::open(&name, 64),
            Err(OpenError::NotFound)
        ));
        let owner = OwnedSegment::create(&name, 64).unwrap();
        // SAFETY: 64 bytes mapped
        unsafe {
            assert!(std::slice::from_raw_parts(owner.ptr(), 64)
                .iter()
                .all(|&b| b == 0));
            owner.ptr().add(8).write(42);
        }
        let reader = OpenedSegment::open(&name, 64).unwrap();
        // SAFETY: as above
        assert_eq!(unsafe { reader.ptr().add(8).read() }, 42);
        assert!(
            OwnedSegment::create(&name, 64).is_err(),
            "one owner at a time"
        );
        drop(reader);
        drop(owner);
        assert!(matches!(
            OpenedSegment::open(&name, 64),
            Err(OpenError::NotFound)
        ));
        OwnedSegment::create(&name, 64).unwrap();
    }

    #[test]
    fn a_reader_waiting_on_the_counter_is_woken_by_the_owner() {
        let name = segment_name("wake");
        let owner = OwnedSegment::create(&name, 64).unwrap();
        let reader = OpenedSegment::open(&name, 64).unwrap();
        let word = owner.ptr() as *mut u32;
        // the wait itself, on this thread, released by a bump from another
        let bumper_word = word as usize;
        let owner_ptr = &owner as *const OwnedSegment as usize;
        let bumper = std::thread::spawn(move || {
            std::thread::sleep(std::time::Duration::from_millis(50));
            // SAFETY: the counter is inside the live segment; the owner outlives the thread
            unsafe {
                AtomicU32::from_ptr(bumper_word as *mut u32).fetch_add(1, Ordering::Release);
                (*(owner_ptr as *const OwnedSegment)).wake(bumper_word as *mut u32);
            }
        });
        let before = std::time::Instant::now();
        reader.wait(reader.ptr() as *mut u32, 0, 5_000_000_000);
        let waited = before.elapsed();
        bumper.join().unwrap();
        assert!(waited < std::time::Duration::from_secs(2), "{waited:?}");
        // SAFETY: as above
        assert_eq!(
            unsafe { AtomicU32::from_ptr(reader.ptr() as *mut u32).load(Ordering::Acquire) },
            1
        );
        // with nothing changing, the wait ends at the timeout
        let before = std::time::Instant::now();
        reader.wait(reader.ptr() as *mut u32, 1, 30_000_000);
        assert!(before.elapsed() >= std::time::Duration::from_millis(20));
    }

    /// The driver and a tool can wait at once: every publish must wake all of them, not one.
    #[test]
    fn every_waiting_reader_is_woken_by_each_publish() {
        let name = segment_name("wake-all");
        let owner = OwnedSegment::create(&name, 64).unwrap();
        let readers: Vec<_> = (0..3)
            .map(|_| {
                let reader = OpenedSegment::open(&name, 64).unwrap();
                std::thread::spawn(move || {
                    let word = reader.ptr() as *mut u32;
                    let mut slowest = std::time::Duration::ZERO;
                    for seen in 0..3 {
                        let before = std::time::Instant::now();
                        reader.wait(word, seen, 5_000_000_000);
                        slowest = slowest.max(before.elapsed());
                        // SAFETY: the counter is inside the live segment
                        while unsafe { AtomicU32::from_ptr(word) }.load(Ordering::Acquire) == seen {
                            std::thread::yield_now();
                        }
                    }
                    slowest
                })
            })
            .collect();
        let word = owner.ptr() as *mut u32;
        for _ in 0..3 {
            std::thread::sleep(std::time::Duration::from_millis(100));
            // SAFETY: as above
            unsafe { AtomicU32::from_ptr(word) }.fetch_add(1, Ordering::Release);
            owner.wake(word);
        }
        for reader in readers {
            let slowest = reader.join().unwrap();
            assert!(slowest < std::time::Duration::from_secs(2), "{slowest:?}");
        }
    }

    #[test]
    fn a_system_library_loads_and_resolves_a_symbol() {
        #[cfg(unix)]
        let (lib, sym) = ("libc.so.6", c"getpid");
        #[cfg(windows)]
        let (lib, sym) = ("kernel32.dll", c"GetCurrentProcessId");
        let lib = super::dylib::Library::open(std::path::Path::new(lib)).unwrap();
        assert!(!lib.symbol(sym).is_null());
        assert!(lib.symbol(c"cv1touch_no_such_symbol").is_null());
        assert!(
            super::dylib::Library::open(std::path::Path::new("cv1touch-no-such-lib")).is_none()
        );
    }

    #[test]
    fn a_private_file_is_created_once_and_read_back() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let path = dir.join("a/b/c.json");
        fs::create_private_dir_all(path.parent().unwrap()).unwrap();
        use std::io::{Read, Write};
        fs::create_private(&path).unwrap().write_all(b"{}").unwrap();
        assert!(fs::create_private(&path).is_err(), "never overwrites");
        let mut s = String::new();
        fs::open_read_nofollow(&path)
            .unwrap()
            .read_to_string(&mut s)
            .unwrap();
        assert_eq!(s, "{}");
        fs::sync_dir(path.parent().unwrap()).unwrap();
    }

    #[test]
    fn a_rename_replaces_the_target() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        std::fs::write(dir.join("new"), "new").unwrap();
        std::fs::write(dir.join("old"), "old").unwrap();
        fs::rename_replacing(&dir.join("new"), &dir.join("old")).unwrap();
        assert_eq!(std::fs::read_to_string(dir.join("old")).unwrap(), "new");
        assert!(!dir.join("new").exists());
    }

    #[test]
    fn a_directory_swap_leaves_the_old_contents_in_the_stage() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let (stage, live) = (dir.join("stage"), dir.join("live"));
        std::fs::create_dir(&stage).unwrap();
        std::fs::write(stage.join("v"), "2").unwrap();
        fs::swap_dir(&stage, &live, false).unwrap();
        assert_eq!(std::fs::read_to_string(live.join("v")).unwrap(), "2");
        std::fs::create_dir(&stage).unwrap();
        std::fs::write(stage.join("v"), "3").unwrap();
        fs::swap_dir(&stage, &live, true).unwrap();
        assert_eq!(std::fs::read_to_string(live.join("v")).unwrap(), "3");
        assert_eq!(std::fs::read_to_string(stage.join("v")).unwrap(), "2");
        // without `exists`, an existing target is never replaced
        std::fs::create_dir(dir.join("other")).unwrap();
        assert!(fs::swap_dir(&dir.join("other"), &live, false).is_err());
        assert_eq!(std::fs::read_to_string(live.join("v")).unwrap(), "3");
    }
    #[test]
    fn usb_identity_read_failures_are_unknown_instead_of_absent() {
        let result = super::usb::instance(
            0x2833,
            Err(std::io::Error::from(std::io::ErrorKind::PermissionDenied)),
        );
        assert_eq!(
            result.unwrap_err().kind(),
            std::io::ErrorKind::PermissionDenied
        );
    }

    #[test]
    fn usb_identity_requires_a_valid_product_for_the_requested_vendor() {
        for id in [r"USB\VID_2833\CAMERA1", r"USB\VID_2833&PID_02ZZ\CAMERA1"] {
            assert!(
                super::usb::instance(0x2833, Ok(id.into())).is_err(),
                "invalid identity became known absence: {id}"
            );
        }
        let id = r"USB\VID_2833&PID_0211\CAMERA1";
        assert_eq!(
            super::usb::instance(0x2833, Ok(id.into())).unwrap(),
            Some((id.into(), 0x0211))
        );
        assert!(
            super::usb::instance(0x2833, Ok(r"USB\ROOT_HUB30\HUB1".into()))
                .unwrap()
                .is_none()
        );
        assert!(
            super::usb::instance(0x2833, Ok(r"HID\VID_1234\OTHER".into()))
                .unwrap()
                .is_none()
        );
    }

    #[test]
    fn a_cleared_waker_does_not_wake_a_later_wait() {
        use super::hid::{Waker, Woke};
        use std::time::Duration;
        let a = Waker::new().unwrap();
        let b = Waker::new().unwrap();
        a.wake();
        a.clear();
        assert_eq!(
            a.wait_with(&b, Some(Duration::from_millis(20))).unwrap(),
            Woke::default()
        );
        a.wake();
        b.wake();
        a.clear();
        assert_eq!(
            a.wait_with(&b, Some(Duration::from_secs(5))).unwrap(),
            Woke {
                report: false,
                waker: true,
            }
        );
    }
}
