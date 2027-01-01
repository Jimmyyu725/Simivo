//! Best-effort Linux memory counters for City audit ticks.

use std::fs::File;
use std::io::{ErrorKind, Read};

/// RSS, high-water RSS, anonymous RSS and private dirty memory in KiB,
/// followed by the current cgroup v2 usage in bytes. Missing counters are zero.
pub fn sample() -> [u64; 5] {
    let mut buf = [0; 8192];
    let [rss, hwm, anon] = status_kib(read("/proc/self/status", &mut buf));
    let dirty = kib(read("/proc/self/smaps_rollup", &mut buf), b"Private_Dirty:");
    // Resolve membership on each audit so a move between scopes is reflected.
    let current =
        current_path(read("/proc/self/cgroup", &mut buf)).map(|path| parse_u64(read(&path, &mut buf))).unwrap_or(0);
    [rss, hwm, anon, dirty, current]
}

// procfs reports a size of zero and can return short reads. If the buffer
// fills, keep complete lines only, never a truncated number or cgroup path.
fn read<'a>(path: &str, buf: &'a mut [u8]) -> &'a [u8] {
    let Ok(mut file) = File::open(path) else {
        return &[];
    };
    let mut len = 0;
    while len < buf.len() {
        match file.read(&mut buf[len..]) {
            Ok(0) => return &buf[..len],
            Ok(n) => len += n,
            Err(e) if e.kind() == ErrorKind::Interrupted => continue,
            Err(_) => return &[],
        }
    }
    let end = buf.iter().rposition(|&b| b == b'\n').map_or(0, |i| i + 1);
    &buf[..end]
}

fn status_kib(status: &[u8]) -> [u64; 3] {
    [kib(status, b"VmRSS:"), kib(status, b"VmHWM:"), kib(status, b"RssAnon:")]
}

fn kib(data: &[u8], key: &[u8]) -> u64 {
    data.split(|&b| b == b'\n')
        .find_map(|line| line.strip_prefix(key)?.trim_ascii().strip_suffix(b"kB"))
        .map(parse_u64)
        .unwrap_or(0)
}

fn parse_u64(data: &[u8]) -> u64 {
    std::str::from_utf8(data.trim_ascii()).ok().and_then(|s| s.parse().ok()).unwrap_or(0)
}

fn current_path(membership: &[u8]) -> Option<String> {
    let path = membership.split(|&b| b == b'\n').find_map(|line| line.strip_prefix(b"0::/"))?;
    let group = std::str::from_utf8(path).ok()?;
    if group.split('/').any(|part| matches!(part, "." | "..")) {
        return None;
    }
    let mut path = String::with_capacity(group.len() + 32);
    path.push_str("/sys/fs/cgroup/");
    if !group.is_empty() {
        path.push_str(group);
        path.push('/');
    }
    path.push_str("memory.current");
    Some(path)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_exact_fields_in_sample_order() {
        let status = b"Name:\t\xff\nVmHWM:\t 4096 kB\nVmRSS: 3072 kB\nRssFile: 1024 kB\nRssAnon: 2048 kB\n";
        assert_eq!(status_kib(status), [3072, 4096, 2048]);
        let rollup = b"Shared_Dirty: 12 kB\nPrivate_Clean: 13 kB\nPrivate_Dirty:     14 kB\n";
        assert_eq!(kib(rollup, b"Private_Dirty:"), 14);
        assert_eq!(parse_u64(b"5368709120\n"), 5_368_709_120);
    }

    #[test]
    fn missing_or_invalid_counters_are_independent() {
        assert_eq!(status_kib(b"VmRSS: ? kB\nRssAnon: 18 kB\n"), [0, 0, 18]);
        assert_eq!(kib(b"Private_Dirty: 42 MB\n", b"Private_Dirty:"), 0);
        assert_eq!(parse_u64(b"18446744073709551616"), 0);
        assert_eq!(parse_u64(b""), 0);
    }

    #[test]
    fn resolves_only_the_unified_hierarchy() {
        let membership = b"5:memory:/legacy\n0::/user.slice/city.scope\n";
        assert_eq!(current_path(membership).as_deref(), Some("/sys/fs/cgroup/user.slice/city.scope/memory.current"));
        assert_eq!(current_path(b"0::/\n").as_deref(), Some("/sys/fs/cgroup/memory.current"));
        assert_eq!(current_path(b"5:memory:/legacy\n"), None);
        assert_eq!(current_path(b"0::/../outside\n"), None);
    }
}
