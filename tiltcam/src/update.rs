//! Self-update from GitHub releases.
//!
//! Every release carries `update.json` (version, notes, and the SHA-256 of each
//! platform's update archive) and `update.json.sig`, an Ed25519 signature of
//! the manifest's exact bytes made by CI with the key in the
//! `TILTCAM_UPDATE_SIGNING_KEY` secret. The app fetches the manifest of the
//! latest release, refuses it unless the signature verifies against
//! [`PUBLIC_KEY_B64`], and offers an update only when the version is newer.
//! Archives are downloaded from the release named by the signed version and
//! must match the signed hash before anything on disk is touched.
//!
//! Installing replaces what is running:
//! * macOS: the whole `TiltCAM.app` bundle is swapped for the new one.
//! * Windows: an installed copy (one with Inno's `unins000.exe` beside it) runs
//!   the new installer silently; a portable copy renames the running
//!   executables to `*.old` and drops the new ones in place.
//! * Linux: a copy in a writable folder (the tarball) is replaced in place; a
//!   packaged copy (the .deb) is pointed at the release page instead.

use base64::Engine;
use ed25519_dalek::{Signature, VerifyingKey};
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

pub const REPO: &str = "hobleyd/tiltcam";
/// Raw 32-byte Ed25519 public key, base64. The private half signs releases in CI.
pub const PUBLIC_KEY_B64: &str = "6/zBbIksPI5+s3TBx/vBg0y8duD9GLO/K9V0OjVntww=";
pub const CURRENT_VERSION: &str = env!("CARGO_PKG_VERSION");

const MAX_MANIFEST: u64 = 1 << 20;
const MAX_ARCHIVE: u64 = 512 << 20;

#[derive(Clone, Debug, Deserialize)]
pub struct Manifest {
    pub version: String,
    #[serde(default)]
    pub notes: String,
    /// Release page, for manual downloads.
    pub url: String,
    pub assets: BTreeMap<String, Asset>,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Asset {
    pub name: String,
    pub sha256: String,
}

impl Manifest {
    fn asset_url(&self, a: &Asset) -> String {
        format!("https://github.com/{REPO}/releases/download/{}/{}", self.version, a.name)
    }
}

/// What a finished install asks the app to do.
#[cfg_attr(not(windows), allow(dead_code))]
pub enum Installed {
    /// Start this program, then quit.
    Relaunch(std::process::Command),
    /// The new installer is running and will restart the app: just quit.
    Quit,
}

/// Download progress: bytes so far and total (0 while unknown).
#[derive(Default)]
pub struct Progress {
    pub done: AtomicU64,
    pub total: AtomicU64,
}

impl Progress {
    pub fn fraction(&self) -> Option<f32> {
        let t = self.total.load(Ordering::Relaxed);
        (t > 0).then(|| self.done.load(Ordering::Relaxed) as f32 / t as f32)
    }
}

fn agent() -> ureq::Agent {
    ureq::Agent::config_builder()
        .timeout_global(Some(std::time::Duration::from_secs(600)))
        .user_agent(format!("tiltcam-updater/{CURRENT_VERSION}"))
        .build()
        .into()
}

fn fetch_small(agent: &ureq::Agent, url: &str) -> anyhow::Result<Option<Vec<u8>>> {
    match agent.get(url).call() {
        Ok(mut r) => Ok(Some(r.body_mut().with_config().limit(MAX_MANIFEST).read_to_vec()?)),
        // No manifest yet: a release still being built, or none published.
        Err(ureq::Error::StatusCode(404)) => Ok(None),
        Err(e) => Err(e.into()),
    }
}

/// Parse `MAJOR.MINOR.PATCH` (anything after `-` or `+` is ignored).
fn parse_version(v: &str) -> Option<[u64; 3]> {
    let core = v.trim().trim_start_matches('v').split(['-', '+']).next()?;
    let mut it = core.split('.').map(|p| p.parse::<u64>().ok());
    let r = [it.next()??, it.next()??, it.next()??];
    it.next().is_none().then_some(r)
}

pub fn is_newer(remote: &str, local: &str) -> bool {
    matches!((parse_version(remote), parse_version(local)), (Some(r), Some(l)) if r > l)
}

fn verify_with(key: &[u8; 32], data: &[u8], sig_b64: &str) -> anyhow::Result<()> {
    let b64 = base64::engine::general_purpose::STANDARD;
    let sig: [u8; 64] = b64
        .decode(sig_b64.trim())?
        .try_into()
        .map_err(|_| anyhow::anyhow!("signature is not 64 bytes"))?;
    VerifyingKey::from_bytes(key)?
        .verify_strict(data, &Signature::from_bytes(&sig))
        .map_err(|_| anyhow::anyhow!("update manifest signature does not verify"))
}

fn public_key() -> [u8; 32] {
    base64::engine::general_purpose::STANDARD
        .decode(PUBLIC_KEY_B64)
        .ok()
        .and_then(|k| k.try_into().ok())
        .expect("PUBLIC_KEY_B64 is a 32-byte base64 key")
}

/// Key in the manifest's `assets` for this build, if releases carry one.
pub fn platform_key() -> Option<&'static str> {
    if cfg!(target_os = "macos") {
        Some("macos")
    } else if cfg!(all(target_os = "windows", target_arch = "x86_64")) {
        Some("windows")
    } else if cfg!(all(target_os = "linux", target_arch = "x86_64")) {
        Some("linux")
    } else {
        None
    }
}

/// Fetch and verify the latest release's manifest. `Ok(None)` means no
/// manifest is published (yet); a newer version is up to the caller to judge.
pub fn fetch_manifest() -> anyhow::Result<Option<Manifest>> {
    let agent = agent();
    let base = format!("https://github.com/{REPO}/releases/latest/download");
    let Some(data) = fetch_small(&agent, &format!("{base}/update.json"))? else { return Ok(None) };
    let Some(sig) = fetch_small(&agent, &format!("{base}/update.json.sig"))? else {
        anyhow::bail!("the latest release has update.json but no signature")
    };
    verify_with(&public_key(), &data, &String::from_utf8_lossy(&sig))?;
    let m: Manifest = serde_json::from_slice(&data)?;
    if parse_version(&m.version).is_none() {
        anyhow::bail!("update manifest has a malformed version '{}'", m.version);
    }
    Ok(Some(m))
}

/// The newer release, if there is one.
pub fn check() -> anyhow::Result<Option<Manifest>> {
    Ok(fetch_manifest()?.filter(|m| is_newer(&m.version, CURRENT_VERSION)))
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// Download `asset` to `dest`, checking its size limit and signed hash.
fn download(m: &Manifest, asset: &Asset, dest: &Path, progress: &Progress) -> anyhow::Result<()> {
    let mut resp = agent().get(&m.asset_url(asset)).call()?;
    let total = resp.body().content_length().unwrap_or(0);
    if total > MAX_ARCHIVE {
        anyhow::bail!("{} is unexpectedly large ({total} bytes)", asset.name);
    }
    progress.total.store(total, Ordering::Relaxed);
    progress.done.store(0, Ordering::Relaxed);
    let mut reader = resp.body_mut().with_config().limit(MAX_ARCHIVE).reader();
    let mut out = std::fs::File::create(dest)?;
    let mut hasher = Sha256::new();
    let mut buf = vec![0u8; 64 * 1024];
    loop {
        let n = reader.read(&mut buf)?;
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
        std::io::Write::write_all(&mut out, &buf[..n])?;
        progress.done.fetch_add(n as u64, Ordering::Relaxed);
    }
    out.sync_all()?;
    let got = hex(&hasher.finalize());
    if !got.eq_ignore_ascii_case(asset.sha256.trim()) {
        let _ = std::fs::remove_file(dest);
        anyhow::bail!("{} failed its checksum (got {got}, expected {})", asset.name, asset.sha256);
    }
    Ok(())
}

/// Unpack a .tar.gz into `dir` (entries that would land outside it are refused by `tar`).
fn extract(archive: &Path, dir: &Path) -> anyhow::Result<()> {
    let gz = flate2::read::GzDecoder::new(std::fs::File::open(archive)?);
    let mut tar = tar::Archive::new(gz);
    tar.set_preserve_permissions(true);
    tar.unpack(dir)?;
    Ok(())
}

/// A fresh scratch folder next to `target`, so the final renames stay on one volume.
fn staging_dir(target_parent: &Path) -> anyhow::Result<PathBuf> {
    let dir = target_parent.join(format!(".tiltcam-update-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).map_err(|e| {
        anyhow::anyhow!("can't write to {} ({e}); download the update from the release page instead", target_parent.display())
    })?;
    Ok(dir)
}

fn current_exe() -> anyhow::Result<PathBuf> {
    Ok(std::env::current_exe()?.canonicalize()?)
}

/// Delete leftovers of a previous update (Windows can't delete a running exe,
/// so the old ones are renamed and removed on the next start).
pub fn cleanup() {
    if let Ok(exe) = current_exe()
        && let Some(dir) = exe.parent()
        && let Ok(rd) = std::fs::read_dir(dir)
    {
        for e in rd.flatten() {
            let n = e.file_name().to_string_lossy().into_owned();
            if n.ends_with(".exe.old") || n.starts_with(".tiltcam-update-") {
                let _ = std::fs::remove_file(e.path()).or_else(|_| std::fs::remove_dir_all(e.path()));
            }
        }
    }
}

/// Download and install `m` over the running copy.
pub fn install(m: &Manifest, progress: &Progress) -> anyhow::Result<Installed> {
    let key = platform_key().ok_or_else(|| anyhow::anyhow!("no automatic updates for this platform; see {}", m.url))?;
    let exe = current_exe()?;
    #[cfg(target_os = "macos")]
    {
        let _ = key;
        install_macos(m, progress, &exe)
    }
    #[cfg(target_os = "windows")]
    {
        let dir = exe.parent().unwrap().to_path_buf();
        if dir.join("unins000.exe").exists()
            && let Some(inst) = m.assets.get("windows-installer")
        {
            let path = std::env::temp_dir().join(&inst.name);
            download(m, inst, &path, progress)?;
            // Reinstall the same way it was installed: per user or for everyone.
            let per_user = std::env::var_os("LOCALAPPDATA").is_some_and(|l| dir.starts_with(PathBuf::from(l).canonicalize().unwrap_or_default()));
            std::process::Command::new(&path)
                .args(["/SILENT", "/SUPPRESSMSGBOXES", "/NORESTART", "/CLOSEAPPLICATIONS"])
                .arg(if per_user { "/CURRENTUSER" } else { "/ALLUSERS" })
                .spawn()?;
            return Ok(Installed::Quit);
        }
        replace_files(m, m.assets.get(key), progress, &exe, &["tiltcam.exe", "tiltcam-cli.exe"])
    }
    #[cfg(target_os = "linux")]
    {
        if exe.starts_with("/usr") {
            anyhow::bail!("this copy was installed as a package; download the new .deb from the release page");
        }
        replace_files(m, m.assets.get(key), progress, &exe, &["tiltcam", "tiltcam-cli"])
    }
    #[cfg(not(any(target_os = "macos", target_os = "windows", target_os = "linux")))]
    {
        let _ = (key, exe, progress);
        anyhow::bail!("no automatic updates for this platform; see {}", m.url)
    }
}

#[cfg(target_os = "macos")]
fn install_macos(m: &Manifest, progress: &Progress, exe: &Path) -> anyhow::Result<Installed> {
    let bundle = exe
        .ancestors()
        .find(|p| p.extension().is_some_and(|e| e == "app"))
        .ok_or_else(|| anyhow::anyhow!("not running from TiltCAM.app; download the update from the release page"))?
        .to_path_buf();
    if bundle.to_string_lossy().contains("/AppTranslocation/") || bundle.starts_with("/Volumes") {
        anyhow::bail!("move TiltCAM.app into Applications (and open it from there) so it can update itself");
    }
    let asset = m.assets.get("macos").ok_or_else(|| anyhow::anyhow!("release has no macOS update archive"))?;
    let parent = bundle.parent().unwrap();
    let stage = staging_dir(parent)?;
    let result = (|| {
        let archive = stage.join(&asset.name);
        download(m, asset, &archive, progress)?;
        let unpacked = stage.join("new");
        extract(&archive, &unpacked)?;
        let new_app = unpacked.join("TiltCAM.app");
        if !new_app.join("Contents/MacOS/tiltcam").is_file() {
            anyhow::bail!("update archive has no TiltCAM.app");
        }
        let old = stage.join("old.app");
        std::fs::rename(&bundle, &old)?;
        if let Err(e) = std::fs::rename(&new_app, &bundle) {
            let _ = std::fs::rename(&old, &bundle);
            return Err(e.into());
        }
        Ok(())
    })();
    let _ = std::fs::remove_dir_all(&stage);
    result?;
    let mut cmd = std::process::Command::new("/usr/bin/open");
    cmd.arg("-n").arg(&bundle);
    Ok(Installed::Relaunch(cmd))
}

/// Swap the named executables beside `exe` for the ones in the archive.
#[cfg(any(target_os = "windows", target_os = "linux"))]
fn replace_files(m: &Manifest, asset: Option<&Asset>, progress: &Progress, exe: &Path, names: &[&str]) -> anyhow::Result<Installed> {
    let asset = asset.ok_or_else(|| anyhow::anyhow!("release has no update archive for this platform"))?;
    let dir = exe.parent().unwrap();
    let stage = staging_dir(dir)?;
    let result = (|| {
        let archive = stage.join(&asset.name);
        download(m, asset, &archive, progress)?;
        let unpacked = stage.join("new");
        extract(&archive, &unpacked)?;
        let gui = exe.file_name().unwrap();
        if !unpacked.join(gui).is_file() {
            anyhow::bail!("update archive has no {}", gui.to_string_lossy());
        }
        for name in names {
            let new = unpacked.join(name);
            let target = dir.join(name);
            if !new.is_file() || !target.exists() {
                continue;
            }
            if cfg!(windows) {
                // A running .exe can be renamed but not overwritten.
                let old = dir.join(format!("{name}.old"));
                let _ = std::fs::remove_file(&old);
                std::fs::rename(&target, &old)?;
                if let Err(e) = std::fs::rename(&new, &target) {
                    let _ = std::fs::rename(&old, &target);
                    return Err(e.into());
                }
            } else {
                std::fs::rename(&new, &target)?;
            }
        }
        Ok(())
    })();
    let _ = std::fs::remove_dir_all(&stage);
    result?;
    Ok(Installed::Relaunch(std::process::Command::new(exe)))
}

/// Open a URL in the default browser.
pub fn open_url(url: &str) {
    let mut cmd = if cfg!(target_os = "macos") {
        std::process::Command::new("open")
    } else if cfg!(windows) {
        let mut c = std::process::Command::new("explorer");
        c.arg(url);
        let _ = c.spawn();
        return;
    } else {
        std::process::Command::new("xdg-open")
    };
    let _ = cmd.arg(url).spawn();
}

/// `tiltcam --check-update` / `tiltcam --update`: the same flow without the GUI.
pub fn run_cli(apply: bool) -> i32 {
    println!("TiltCAM {CURRENT_VERSION}");
    let m = match check() {
        Ok(Some(m)) => m,
        Ok(None) => {
            println!("Up to date.");
            return 0;
        }
        Err(e) => {
            eprintln!("Update check failed: {e:#}");
            return 1;
        }
    };
    println!("TiltCAM {} is available: {}", m.version, m.url);
    if !apply {
        return 0;
    }
    match install(&m, &Progress::default()) {
        Ok(_) => {
            println!("Updated to {}.", m.version);
            0
        }
        Err(e) => {
            eprintln!("Update failed: {e:#}");
            1
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ed25519_dalek::{Signer, SigningKey};

    #[test]
    fn versions() {
        assert!(is_newer("0.2.0", "0.1.9"));
        assert!(is_newer("1.0.0", "0.99.99"));
        assert!(is_newer("v0.1.10", "0.1.9"));
        assert!(!is_newer("0.1.0", "0.1.0"));
        assert!(!is_newer("0.1.0", "0.2.0"));
        assert!(!is_newer("garbage", "0.1.0"));
        assert!(!is_newer("0.2", "0.1.0"));
        assert_eq!(parse_version("1.2.3-beta+7"), Some([1, 2, 3]));
    }

    #[test]
    fn signatures() {
        let sk = SigningKey::from_bytes(&[7u8; 32]);
        let pk = sk.verifying_key().to_bytes();
        let data = br#"{"version":"9.9.9"}"#;
        let sig = base64::engine::general_purpose::STANDARD.encode(sk.sign(data).to_bytes());
        verify_with(&pk, data, &sig).unwrap();
        verify_with(&pk, data, &format!("{sig}\n")).unwrap();
        assert!(verify_with(&pk, br#"{"version":"9.9.8"}"#, &sig).is_err());
        assert!(verify_with(&public_key(), data, &sig).is_err());
        assert!(verify_with(&pk, data, "AAAA").is_err());
        assert_eq!(public_key().len(), 32);
    }

    #[test]
    fn manifest_parses() {
        let m: Manifest = serde_json::from_str(
            r#"{"version":"0.2.0","notes":"- x","url":"https://example.invalid/r",
                "assets":{"macos":{"name":"a.tar.gz","sha256":"00"}}}"#,
        )
        .unwrap();
        assert_eq!(m.asset_url(&m.assets["macos"]), format!("https://github.com/{REPO}/releases/download/0.2.0/a.tar.gz"));
    }

    #[test]
    fn extract_tarball() {
        let dir = std::env::temp_dir().join(format!("tiltcam-extract-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let archive = dir.join("t.tar.gz");
        {
            let gz = flate2::write::GzEncoder::new(std::fs::File::create(&archive).unwrap(), flate2::Compression::fast());
            let mut b = tar::Builder::new(gz);
            let mut h = tar::Header::new_gnu();
            h.set_size(5);
            h.set_mode(0o755);
            h.set_cksum();
            b.append_data(&mut h, "TiltCAM.app/Contents/MacOS/tiltcam", &b"hello"[..]).unwrap();
            b.into_inner().unwrap().finish().unwrap();
        }
        extract(&archive, &dir.join("out")).unwrap();
        assert_eq!(std::fs::read(dir.join("out/TiltCAM.app/Contents/MacOS/tiltcam")).unwrap(), b"hello");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
