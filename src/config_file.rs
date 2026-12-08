// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Crash-safe replacement of configuration files, with timestamped backups kept to a bound.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use crate::platform::fs;

/// How many `<name>.bak-*` backups of one file are kept; older ones are removed.
pub const KEPT_BACKUPS: usize = 10;

fn unix_nanos() -> u128 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos())
}

/// A temporary name beside `path` that no other writer uses, short whatever `path`'s name.
fn staging(path: &Path) -> PathBuf {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    fs::parent_dir(path).join(format!(
        ".cv1touch-{}-{}-{}.tmp",
        std::process::id(),
        unix_nanos(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ))
}

/// Flushes `dir`'s entries to disk; a filesystem that cannot flush a directory is not an error.
pub fn sync_dir(dir: &Path) -> std::io::Result<()> {
    match fs::sync_dir(dir) {
        Err(e)
            if matches!(
                e.kind(),
                std::io::ErrorKind::Unsupported | std::io::ErrorKind::InvalidInput
            ) =>
        {
            Ok(())
        }
        result => result,
    }
}

/// Replaces `path` with `bytes`: written to a temporary file of its own beside it, flushed to
/// disk, renamed over it and the directories flushed, so that `path` holds either the whole old
/// file or the whole new one, even after a crash or power cut. An existing file's permissions
/// are kept. Failing to flush the directories is an error, though the new file is in place.
pub fn write(path: &Path, bytes: &[u8]) -> Result<(), String> {
    match write_with(path, bytes, rename) {
        Ok(None) => Ok(()),
        Ok(Some(not_durable)) => Err(not_durable),
        Err(failed) => Err(failed.message),
    }
}

/// A save that failed; `renamed` when the staged file was renamed, so that the file in place
/// may be neither the old one nor durable.
struct Failed {
    message: String,
    renamed: bool,
}

/// Puts the staged file `from` in place of `to`: whether it is as durable as the platform makes
/// a rename (see `platform::fs::rename_replacing_durably`).
fn rename(from: &Path, to: &Path) -> Result<bool, String> {
    fs::rename_replacing_durably(from, to).map_err(|e| format!("{}: {e}", to.display()))
}

/// `write`, putting the staged file in place with `commit`. Once it is in place, gives the
/// error flushing it, if any.
fn write_with(
    path: &Path,
    bytes: &[u8],
    commit: impl FnOnce(&Path, &Path) -> Result<bool, String>,
) -> Result<Option<String>, Failed> {
    let (dirs, durable) = replace(path, bytes, commit)?;
    if !durable {
        return Ok(Some(format!(
            "{} is written but not yet durable: its rename could not be written through",
            path.display()
        )));
    }
    for dir in dirs {
        if let Err(e) = sync_dir(&dir) {
            return Ok(Some(format!(
                "{} is written but not yet durable ({}: {e})",
                path.display(),
                dir.display()
            )));
        }
    }
    Ok(None)
}

/// `write` up to the rename; returns the directories whose entries changed, to flush.
fn replace(
    path: &Path,
    bytes: &[u8],
    commit: impl FnOnce(&Path, &Path) -> Result<bool, String>,
) -> Result<(Vec<PathBuf>, bool), Failed> {
    let failed = |message| Failed {
        message,
        renamed: false,
    };
    let dir = fs::parent_dir(path);
    // the directories created here, whose own entries need flushing in their parents
    let created: Vec<PathBuf> = dir
        .ancestors()
        .take_while(|d| !d.as_os_str().is_empty() && std::fs::symlink_metadata(d).is_err())
        .map(Path::to_path_buf)
        .collect();
    std::fs::create_dir_all(dir).map_err(|e| failed(format!("{}: {e}", dir.display())))?;
    let tmp = staging(path);
    let mut file =
        fs::create_private(&tmp).map_err(|e| failed(format!("{}: {e}", tmp.display())))?;
    let staged = (|| {
        file.write_all(bytes)?;
        if let Ok(m) = std::fs::metadata(path) {
            file.set_permissions(m.permissions())?;
        }
        file.sync_all()
    })();
    drop(file);
    staged.map_err(|e| {
        let _ = std::fs::remove_file(&tmp);
        failed(format!("{}: {e}", path.display()))
    })?;
    let durable = commit(&tmp, path).map_err(|message| Failed {
        message,
        // gone from its staging name: it was renamed, whatever came after
        renamed: std::fs::remove_file(&tmp)
            .is_err_and(|e| e.kind() == std::io::ErrorKind::NotFound),
    })?;
    let mut dirs = vec![dir.to_path_buf()];
    dirs.extend(created.iter().map(|d| fs::parent_dir(d).to_path_buf()));
    Ok((dirs, durable))
}

/// The name of a backup of `path` made at `stamp`, the `k`th by that stamp.
fn backup_name(path: &Path, stamp: u128, k: u32) -> PathBuf {
    let mut name = path.file_name().unwrap_or_default().to_os_string();
    name.push(format!(".bak-{stamp}"));
    if k > 0 {
        name.push(format!("-{k}"));
    }
    path.with_file_name(name)
}

/// Copies `path` to a new backup `<name>.bak-<unix nanoseconds>`, private to this user and
/// flushed to disk, and returns its name. The copy is whole before it takes its name, and a
/// name another backup has is never taken over: the next free `-<k>` after it is used.
pub fn copy_backup(path: &Path) -> std::io::Result<PathBuf> {
    let mut original = std::fs::File::open(path)?;
    let staged = staging(path);
    let mut file = fs::create_private(&staged)?;
    let result = std::io::copy(&mut original, &mut file)
        .and_then(|_| file.sync_all())
        .and_then(|_| publish_backup(&staged, path, unix_nanos(), link));
    // linked under its name, or never named: either way the staging name goes
    let _ = std::fs::remove_file(&staged);
    let backup = result?;
    // the name too is on disk before the file it keeps is replaced
    if let Err(e) = sync_dir(fs::parent_dir(path)) {
        let _ = std::fs::remove_file(&backup);
        return Err(e);
    }
    Ok(backup)
}

/// Links `to` to `from`. Not on Windows, whose new links are not flushed with the file: the
/// backup's name is published there by a rename, which is (see `publish_backup`).
fn link(from: &Path, to: &Path) -> std::io::Result<()> {
    if cfg!(windows) {
        return Err(std::io::ErrorKind::Unsupported.into());
    }
    std::fs::hard_link(from, to)
}

/// Gives the whole file `staged` the first free backup name of `path` at `stamp`. A hard link,
/// or the reservation of a name, fails rather than replace an existing one, so concurrent
/// writers never take the same name.
fn publish_backup(
    staged: &Path,
    path: &Path,
    stamp: u128,
    link: impl Fn(&Path, &Path) -> std::io::Result<()>,
) -> std::io::Result<PathBuf> {
    for k in 0u32.. {
        let b = backup_name(path, stamp, k);
        match link(staged, &b) {
            Ok(()) => return Ok(b),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
            // a filesystem without hard links: the name is reserved with an empty file, which
            // the whole one then replaces
            Err(_) => match fs::create_private(&b) {
                Ok(reserved) => {
                    drop(reserved);
                    return match fs::rename_replacing(staged, &b) {
                        Ok(()) => Ok(b),
                        Err(e) => {
                            let _ = std::fs::remove_file(&b);
                            Err(e)
                        }
                    };
                }
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
                Err(e) => return Err(e),
            },
        }
    }
    Err(std::io::Error::other("no free backup name"))
}

/// Like `write`, but an existing file is first copied to `<name>.bak-<unix nanoseconds>`, which
/// is returned; the file in place is never moved away, and backups beyond `KEPT_BACKUPS` are
/// removed oldest first (see `thin_backups`). A file in place but not yet durable is an error,
/// and its backup is kept.
pub fn replace_with_backup(path: &Path, bytes: &[u8]) -> Result<Option<PathBuf>, String> {
    let replaced = replace_with_backup_committing(path, bytes, rename)?;
    match replaced.not_durable {
        None => Ok(replaced.backup),
        Some(not_durable) => Err(not_durable),
    }
}

/// A file `replace_with_backup_committing` put in place.
pub struct Replaced {
    pub backup: Option<PathBuf>,
    /// Why the file, in place, may not survive a crash: its backup is kept.
    pub not_durable: Option<String>,
}

/// `replace_with_backup`, putting the staged file `from` in place of `to` with `commit`, whose
/// error leaves the file as it was and removes its backup.
pub fn replace_with_backup_committing(
    path: &Path,
    bytes: &[u8],
    commit: impl FnOnce(&Path, &Path) -> Result<bool, String>,
) -> Result<Replaced, String> {
    let backup = if std::fs::metadata(path).is_ok_and(|m| m.is_file()) {
        Some(copy_backup(path).map_err(|e| format!("{}: backup: {e}", path.display()))?)
    } else {
        None
    };
    let not_durable = match write_with(path, bytes, commit) {
        Ok(not_durable) => not_durable,
        Err(failed) => {
            // a file renamed into place, even if then put back, may not be the durable one
            if let (Some(b), false) = (&backup, failed.renamed) {
                remove_backup_if_unchanged(path, b);
            }
            return Err(failed.message);
        }
    };
    if not_durable.is_none() {
        thin_backups(path, backup.as_deref());
    }
    Ok(Replaced {
        backup,
        not_durable,
    })
}

/// Removes `backup` of `path` when `path` still holds the same bytes, after a save that failed:
/// the file is as it was, so the backup would only displace older ones. A rename whose failure
/// is reported after it took place leaves a different file, and the backup is kept.
pub fn remove_backup_if_unchanged(path: &Path, backup: &Path) {
    // a configuration file larger than this is not compared, and its backup stays
    const MAX_COMPARED_BYTES: u64 = 64 * 1024 * 1024;
    let Ok(kept) = read_regular(backup, MAX_COMPARED_BYTES) else {
        return;
    };
    if read_regular(path, kept.len() as u64).is_ok_and(|now| now == kept) {
        let _ = std::fs::remove_file(backup);
    }
}

/// The bytes of the regular file `path`, at most `max` of them: a special file fails without
/// blocking, and a larger one fails without being read past `max`.
pub fn read_regular(path: &Path, max: u64) -> std::io::Result<Vec<u8>> {
    use std::io::Read;
    let file = fs::open_read_nonblocking(path)?;
    if !file.metadata()?.is_file() {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "not a regular file",
        ));
    }
    let mut bytes = Vec::new();
    file.take(max.saturating_add(1)).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > max {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "larger than expected",
        ));
    }
    Ok(bytes)
}

/// The numbers after `<name>.bak-` in a backup's name (`1-2` gives `[1, 2]`), by which backups
/// sort oldest first; None for any other name.
fn backup_stamp(name: &str, prefix: &str) -> Option<Vec<u128>> {
    let rest = name.strip_prefix(prefix)?;
    rest.split('-').map(|n| n.parse().ok()).collect()
}

/// Removes the oldest `<name>.bak-<numbers>` backups of `path` beyond `KEPT_BACKUPS`, whichever
/// tool made them, not counting empty ones; `newest`, the one just made, is kept whatever the clock said. Failures are
/// ignored: a backup left over is harmless.
pub fn thin_backups(path: &Path, newest: Option<&Path>) {
    let prefix = format!(
        "{}.bak-",
        path.file_name().unwrap_or_default().to_string_lossy()
    );
    let Ok(entries) = std::fs::read_dir(fs::parent_dir(path)) else {
        return;
    };
    let mut backups: Vec<(Vec<u128>, PathBuf)> = entries
        .flatten()
        .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
        // an empty one is a name reserved by a save that never finished: it holds no version
        .filter(|e| e.metadata().is_ok_and(|m| m.len() > 0))
        .filter(|e| newest.and_then(Path::file_name) != Some(e.file_name().as_os_str()))
        .filter_map(|e| Some((backup_stamp(e.file_name().to_str()?, &prefix)?, e.path())))
        .collect();
    backups.sort();
    // the new backup keeps its place, unless it is empty and holds no version
    let newest_kept = newest.is_some_and(|n| {
        let n = fs::parent_dir(path).join(n.file_name().unwrap_or_default());
        std::fs::metadata(n).is_ok_and(|m| m.len() > 0)
    });
    let keep = KEPT_BACKUPS - usize::from(newest_kept);
    let excess = backups.len().saturating_sub(keep);
    for (_, old) in backups.drain(..excess) {
        let _ = std::fs::remove_file(old);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn names(dir: &Path) -> Vec<String> {
        let mut v: Vec<String> = std::fs::read_dir(dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            .collect();
        v.sort();
        v
    }

    #[test]
    fn the_backup_is_a_copy_and_the_file_never_leaves_its_place() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("calibration.json");
        assert_eq!(replace_with_backup(&path, b"one").unwrap(), None);
        let b = replace_with_backup(&path, b"two").unwrap().unwrap();
        assert_eq!(std::fs::read(&b).unwrap(), b"one");
        assert_eq!(std::fs::read(&path).unwrap(), b"two");
        // nothing but the file and its backup: no temporary file is left behind
        assert_eq!(names(tmp.path()).len(), 2, "{:?}", names(tmp.path()));
    }

    #[test]
    fn the_file_is_never_missing_while_it_is_replaced() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("registration.json");
        write(&path, b"0").unwrap();
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        struct ReaderGuard {
            stop: std::sync::Arc<std::sync::atomic::AtomicBool>,
            handle: Option<std::thread::JoinHandle<()>>,
        }
        impl Drop for ReaderGuard {
            fn drop(&mut self) {
                self.stop.store(true, Ordering::Relaxed);
                if let Some(handle) = self.handle.take() {
                    let _ = handle.join();
                }
            }
        }
        let mut reader = ReaderGuard {
            stop: stop.clone(),
            handle: Some({
                let (path, stop) = (path.clone(), stop.clone());
                std::thread::spawn(move || {
                    while !stop.load(Ordering::Relaxed) {
                        let bytes = std::fs::read(&path).expect("the file is always in place");
                        assert!(!bytes.is_empty(), "never empty");
                    }
                })
            }),
        };
        for k in 0..200 {
            replace_with_backup(&path, format!("{k}").as_bytes()).unwrap();
        }
        stop.store(true, Ordering::Relaxed);
        reader.handle.take().unwrap().join().unwrap();
    }

    #[test]
    fn backups_are_thinned_to_the_newest_whichever_tool_made_them() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("calibration.json");
        std::fs::write(&path, b"live").unwrap();
        // older backups another tool made, numbered differently
        std::fs::write(tmp.path().join("calibration.json.bak-1"), b"a").unwrap();
        std::fs::write(tmp.path().join("calibration.json.bak-2-5"), b"b").unwrap();
        std::fs::write(tmp.path().join("calibration.json.bak-notes"), b"kept").unwrap();
        std::fs::write(tmp.path().join("other.json.bak-0"), b"kept").unwrap();
        for k in 0..KEPT_BACKUPS + 3 {
            replace_with_backup(&path, format!("{k}").as_bytes()).unwrap();
        }
        let left = names(tmp.path());
        let backups: Vec<_> = left
            .iter()
            .filter(|n| backup_stamp(n, "calibration.json.bak-").is_some())
            .collect();
        assert_eq!(backups.len(), KEPT_BACKUPS, "{left:?}");
        assert!(!left.contains(&"calibration.json.bak-1".to_string()));
        assert!(left.contains(&"calibration.json.bak-notes".to_string()));
        assert!(left.contains(&"other.json.bak-0".to_string()));
    }

    #[test]
    fn the_backup_just_made_is_kept_when_the_clock_went_back() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("calibration.json");
        std::fs::write(&path, b"live").unwrap();
        for k in 0..KEPT_BACKUPS {
            let future = format!("calibration.json.bak-{}", u128::MAX - k as u128);
            std::fs::write(tmp.path().join(future), b"later").unwrap();
        }
        let b = replace_with_backup(&path, b"new").unwrap().unwrap();
        assert_eq!(std::fs::read(&b).unwrap(), b"live");
        assert_eq!(names(tmp.path()).len(), KEPT_BACKUPS + 1);
        // named as found in the directory or not, the new backup is the one kept
        let bare = Path::new(b.file_name().unwrap());
        thin_backups(&path, Some(bare));
        assert!(b.exists());
    }

    #[test]
    fn a_backup_never_takes_the_name_of_another() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("calibration.json");
        std::fs::write(&path, b"live").unwrap();
        std::fs::write(backup_name(&path, 7, 0), b"earlier").unwrap();
        let staged = tmp.path().join("staged");
        std::fs::write(&staged, b"live").unwrap();
        let b = publish_backup(&staged, &path, 7, |a, b| std::fs::hard_link(a, b)).unwrap();
        assert_eq!(b, backup_name(&path, 7, 1));
        assert_eq!(std::fs::read(&b).unwrap(), b"live");
        // on a filesystem without hard links too
        let unsupported = |_: &Path, _: &Path| Err(std::io::ErrorKind::Unsupported.into());
        let b = publish_backup(&staged, &path, 7, unsupported).unwrap();
        assert_eq!(b, backup_name(&path, 7, 2));
        assert_eq!(std::fs::read(&b).unwrap(), b"live");
        assert!(!staged.exists());
        assert_eq!(std::fs::read(backup_name(&path, 7, 0)).unwrap(), b"earlier");
    }

    #[test]
    fn a_first_save_flushes_the_directories_it_made() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("a/b/calibration.json");
        let (dirs, _) = replace(&path, b"one", rename).ok().unwrap();
        assert_eq!(std::fs::read(&path).unwrap(), b"one");
        // the file's own directory, then each new directory's parent
        let expected = [
            tmp.path().join("a/b"),
            tmp.path().join("a"),
            tmp.path().into(),
        ];
        assert_eq!(dirs, expected);
        assert_eq!(
            replace(&path, b"two", rename).ok().unwrap().0,
            [tmp.path().join("a/b")]
        );
        write(&path, b"three").unwrap();
    }

    #[test]
    fn a_backup_goes_after_a_failed_save_only_while_the_file_is_unchanged() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("calibration.json");
        let b = tmp.path().join("calibration.json.bak-1");
        std::fs::write(&b, b"old").unwrap();
        // the rename took place though it was reported to fail
        std::fs::write(&path, b"new").unwrap();
        remove_backup_if_unchanged(&path, &b);
        assert!(b.exists());
        std::fs::write(&path, b"old").unwrap();
        remove_backup_if_unchanged(&path, &b);
        assert!(!b.exists());
        // an empty reservation left by an interrupted save displaces no backup
        std::fs::write(tmp.path().join("calibration.json.bak-0"), b"").unwrap();
        for k in 1..=KEPT_BACKUPS {
            std::fs::write(tmp.path().join(format!("calibration.json.bak-{k}")), b"x").unwrap();
        }
        thin_backups(&path, None);
        assert!(tmp.path().join("calibration.json.bak-1").exists());
        // nor does a new one of an empty file
        let empty = tmp.path().join("calibration.json.bak-99");
        std::fs::write(&empty, b"").unwrap();
        thin_backups(&path, Some(&empty));
        assert!(tmp.path().join("calibration.json.bak-1").exists());
    }

    #[test]
    fn a_refused_commit_leaves_the_file_and_no_backup() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("calibration.json");
        std::fs::write(&path, b"old").unwrap();
        let refused = |_: &Path, _: &Path| Err::<bool, _>("changed".to_string());
        assert!(replace_with_backup_committing(&path, b"new", refused).is_err());
        assert_eq!(std::fs::read(&path).unwrap(), b"old");
        assert_eq!(names(tmp.path()), ["calibration.json"]);
        // renamed, then put back: the file may not be durably the old one, so its backup stays
        let put_back = |from: &Path, to: &Path| {
            std::fs::rename(from, to).unwrap();
            std::fs::write(to, b"old").unwrap();
            Err::<bool, _>("put back".to_string())
        };
        assert!(replace_with_backup_committing(&path, b"new", put_back).is_err());
        assert_eq!(std::fs::read(&path).unwrap(), b"old");
        assert_eq!(names(tmp.path()).len(), 2, "{:?}", names(tmp.path()));
        // in place, but its rename not written through: not durable, and the backups stay
        let unflushed = |from: &Path, to: &Path| {
            std::fs::rename(from, to)
                .map(|()| false)
                .map_err(|e| e.to_string())
        };
        let replaced = replace_with_backup_committing(&path, b"newer", unflushed).unwrap();
        assert!(replaced.not_durable.is_some());
        assert_eq!(std::fs::read(&path).unwrap(), b"newer");
        assert_eq!(names(tmp.path()).len(), 3, "{:?}", names(tmp.path()));
    }

    #[test]
    fn a_failed_write_leaves_the_file_as_it_was() {
        let tmp = tempfile::tempdir().unwrap();
        // the file's directory cannot be created: a file stands in its way
        let blocked = tmp.path().join("blocked");
        std::fs::write(&blocked, b"x").unwrap();
        assert!(replace_with_backup(&blocked.join("calibration.json"), b"new").is_err());
        // the rename fails: a directory stands where the file goes
        let dir = tmp.path().join("calibration.json");
        std::fs::create_dir(&dir).unwrap();
        std::fs::write(dir.join("inside"), b"old").unwrap();
        assert!(write(&dir, b"new").is_err());
        assert_eq!(std::fs::read(dir.join("inside")).unwrap(), b"old");
        assert_eq!(
            names(tmp.path()),
            vec!["blocked".to_string(), "calibration.json".to_string()]
        );
    }
}
