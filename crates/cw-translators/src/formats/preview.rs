//! The preview image of a design file for file browsers (translators-and-derivatives.md
//! §10.2): find the stored thumbnail in the archive, copy it out to a temporary PNG and read
//! it.
//!
//! A design archive keeps `Previews/small.png` (256 pixels) and `Previews/big.png` (1024)
//! in its sub-asset folders. The lookup tries `*Fusion*Previews*<size>.png` first, then
//! `*Active*Previews*<size>.png`, and takes the first entry that matches in archive order.
//! A request of at most 256 pixels takes the small image, a larger one the big image; the
//! image keeps its stored size.

use std::path::{Path, PathBuf};

use super::raster::{Raster, decode_png};

/// Requests up to this many pixels take the small preview.
pub const SMALL_LIMIT: u32 = 256;

/// The lookup patterns, in order, for the small and the big preview.
#[must_use]
pub fn patterns(small: bool) -> [&'static str; 2] {
    if small {
        ["*Fusion*Previews*small.png", "*Active*Previews*small.png"]
    } else {
        ["*Fusion*Previews*big.png", "*Active*Previews*big.png"]
    }
}

/// Matches a name against a wildcard pattern: `*` matches any run of characters
/// (separators included), `?` exactly one, `[...]` one character of a set (ranges `a-z`,
/// negated by a leading `!` or `^`), and `\` takes the next pattern character literally.
/// Without `case_sensitive` both sides are compared in lower case.
#[must_use]
pub fn wildcard_match(pattern: &str, name: &str, case_sensitive: bool) -> bool {
    let fold = |s: &str| -> Vec<char> {
        if case_sensitive {
            s.chars().collect()
        } else {
            s.chars().flat_map(char::to_lowercase).collect()
        }
    };
    let (p, n) = (fold(pattern), fold(name));
    matches(&p, &n)
}

/// One pattern element.
enum Token {
    Any,
    One,
    Char(char),
    Set {
        negated: bool,
        items: Vec<(char, char)>,
    },
}

fn tokens(p: &[char]) -> Vec<Token> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < p.len() {
        match p[i] {
            '*' => out.push(Token::Any),
            '?' => out.push(Token::One),
            '\\' if i + 1 < p.len() => {
                i += 1;
                out.push(Token::Char(p[i]));
            }
            '[' => {
                // A set runs to the next `]` after its first member; without one the `[`
                // is literal.
                let mut j = i + 1;
                let negated = matches!(p.get(j), Some('!' | '^'));
                if negated {
                    j += 1;
                }
                let start = j;
                let close = (start + 1..p.len()).find(|&k| p[k] == ']');
                match close {
                    Some(end) if end > start => {
                        let mut items = Vec::new();
                        let mut k = start;
                        while k < end {
                            if k + 2 < end && p[k + 1] == '-' {
                                items.push((p[k], p[k + 2]));
                                k += 3;
                            } else {
                                items.push((p[k], p[k]));
                                k += 1;
                            }
                        }
                        out.push(Token::Set { negated, items });
                        i = end;
                    }
                    _ => out.push(Token::Char('[')),
                }
            }
            c => out.push(Token::Char(c)),
        }
        i += 1;
    }
    out
}

fn matches(p: &[char], n: &[char]) -> bool {
    let toks = tokens(p);
    // Classic backtracking over the last star.
    let (mut t, mut c) = (0usize, 0usize);
    let mut star: Option<(usize, usize)> = None;
    while c < n.len() {
        let ok = match toks.get(t) {
            Some(Token::One) => true,
            Some(Token::Char(x)) => *x == n[c],
            Some(Token::Set { negated, items }) => {
                items.iter().any(|&(a, b)| a <= n[c] && n[c] <= b) != *negated
            }
            _ => false,
        };
        if ok {
            t += 1;
            c += 1;
        } else if let Some(Token::Any) = toks.get(t) {
            star = Some((t, c));
            t += 1;
        } else if let Some((st, sc)) = star {
            t = st + 1;
            c = sc + 1;
            star = Some((st, sc + 1));
        } else {
            return false;
        }
    }
    toks[t..].iter().all(|k| matches!(k, Token::Any))
}

/// The index of the preview entry among archive entry names (in archive order): the first
/// name matching the first pattern, else the first matching the second. Names are matched
/// whole, without regard to case.
#[must_use]
pub fn find_in_archive<S: AsRef<str>>(names: &[S], small: bool) -> Option<usize> {
    patterns(small).iter().find_map(|pat| {
        names
            .iter()
            .position(|n| wildcard_match(pat, n.as_ref(), false))
    })
}

/// The temporary file name for a source file: its name with everything from the last `.`
/// replaced by `.png` (a name without a dot gains `.png`).
#[must_use]
pub fn temp_png_name(source: &Path) -> String {
    let name = source
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_default();
    match name.rfind('.') {
        // A name ending in a dot keeps it.
        Some(i) if i + 1 == name.len() => format!("{name}.png"),
        Some(i) => format!("{}.png", &name[..i]),
        None => format!("{name}.png"),
    }
}

/// Copies the preview of a design file to `<temp folder>/<temp_png_name>` and returns
/// that path. `None` when the file does not exist, is not an archive or holds no preview.
/// Once an entry is found its path is returned even if copying it out failed, so a stale
/// file of the same name may stand there.
#[must_use]
pub fn extract_to_temp_file(source: &Path, small: bool, temp: &Path) -> Option<PathBuf> {
    if !source.is_file() {
        return None;
    }
    let bytes = std::fs::read(source).ok()?;
    let archive = cw_zip::ZipArchive::new(&bytes).ok()?;
    let names: Vec<String> = archive
        .entries()
        .iter()
        .map(|e| e.name().unwrap_or_default().to_owned())
        .collect();
    let index = find_in_archive(&names, small)?;
    let out = temp.join(temp_png_name(source));
    if let Ok(data) = archive.read(&archive.entries()[index]) {
        let _ = std::fs::write(&out, &data);
    }
    Some(out)
}

/// The preview image of a design file for a request of `size` pixels: copied out to the
/// temporary folder, read and the temporary file removed. `None` when there is no preview
/// or the file at the temporary path is not a readable PNG.
#[must_use]
pub fn thumbnail(source: &Path, size: u32, temp: &Path) -> Option<Raster> {
    let path = extract_to_temp_file(source, size <= SMALL_LIMIT, temp)?;
    let image = std::fs::read(&path).ok().and_then(|b| decode_png(&b).ok());
    let _ = std::fs::remove_file(&path);
    image
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wildcards() {
        assert!(wildcard_match(
            "*Fusion*Previews*small.png",
            "FusionAssetName[Active]/Previews/small.png",
            false
        ));
        assert!(wildcard_match("*fusion*", "A/FUSION/b", false));
        assert!(!wildcard_match("*fusion*", "A/FUSION/b", true));
        assert!(wildcard_match("a?c", "abc", true));
        assert!(!wildcard_match("a?c", "ac", true));
        assert!(wildcard_match("[a-c]x", "bx", true));
        assert!(!wildcard_match("[!a-c]x", "bx", true));
        assert!(wildcard_match("[^a-c]x", "dx", true));
        assert!(wildcard_match("\\*x", "*x", true));
        assert!(!wildcard_match("\\*x", "ax", true));
        assert!(wildcard_match("[x", "[x", true));
        assert!(wildcard_match("**", "", true));
        assert!(!wildcard_match("a", "", true));
        assert!(wildcard_match("*a*b*c", "xxaxxbxxbc", true));
    }

    #[test]
    fn lookup_order() {
        let names = [
            "FusionAssetName[Active]/",
            "Other[Active]/Previews/small.png",
            "FusionAssetName[Active]/Previews/big.png",
            "FusionAssetName[Active]/Previews/SMALL.png",
        ];
        assert_eq!(find_in_archive(&names, true), Some(3));
        assert_eq!(find_in_archive(&names, false), Some(2));
        // Only the second pattern matches.
        assert_eq!(find_in_archive(&names[..2], true), Some(1));
        assert_eq!(find_in_archive(&names[..2], false), None);
    }

    #[test]
    fn temp_names() {
        assert_eq!(temp_png_name(Path::new("/x/Part 1.f3d")), "Part 1.png");
        assert_eq!(temp_png_name(Path::new("a.b.f3d")), "a.b.png");
        assert_eq!(temp_png_name(Path::new("noext")), "noext.png");
        assert_eq!(temp_png_name(Path::new("dot.")), "dot..png");
    }

    #[test]
    fn thumbnails_from_an_archive() {
        let dir = std::env::temp_dir().join(format!("cw_preview_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let image = |w: u32| Raster {
            width: w,
            height: w,
            rgba: (0..w * w * 4).map(|i| (i % 251) as u8).collect(),
        };
        let small = image(4);
        let big = image(8);
        let mut zip = cw_zip::ZipWriter::new(Vec::new(), cw_zip::WriterOptions::default());
        zip.add_file(
            "FusionAssetName[Active]/Previews/small.png",
            &super::super::raster::encode_png(&small),
        )
        .unwrap();
        zip.add_file(
            "FusionAssetName[Active]/Previews/big.png",
            &super::super::raster::encode_png(&big),
        )
        .unwrap();
        let source = dir.join("Design.f3d");
        std::fs::write(&source, zip.finish().unwrap()).unwrap();
        let temp = dir.join("tmp");
        std::fs::create_dir_all(&temp).unwrap();
        assert_eq!(thumbnail(&source, 256, &temp), Some(small));
        assert_eq!(thumbnail(&source, 257, &temp), Some(big));
        // The temporary copy is gone again.
        assert_eq!(std::fs::read_dir(&temp).unwrap().count(), 0);
        // No such file, not an archive, no preview.
        assert_eq!(thumbnail(&dir.join("none.f3d"), 64, &temp), None);
        std::fs::write(dir.join("junk.f3d"), b"junk").unwrap();
        assert_eq!(thumbnail(&dir.join("junk.f3d"), 64, &temp), None);
        let mut zip = cw_zip::ZipWriter::new(Vec::new(), cw_zip::WriterOptions::default());
        zip.add_file("x.txt", b"x").unwrap();
        std::fs::write(dir.join("empty.f3d"), zip.finish().unwrap()).unwrap();
        assert_eq!(
            extract_to_temp_file(&dir.join("empty.f3d"), true, &temp),
            None
        );
        // A preview that is not a PNG: its path is returned, the read fails.
        let mut zip = cw_zip::ZipWriter::new(Vec::new(), cw_zip::WriterOptions::default());
        zip.add_file("Fusion/Previews/small.png", b"not a png")
            .unwrap();
        std::fs::write(dir.join("bad.f3d"), zip.finish().unwrap()).unwrap();
        assert_eq!(
            extract_to_temp_file(&dir.join("bad.f3d"), true, &temp),
            Some(temp.join("bad.png"))
        );
        assert_eq!(thumbnail(&dir.join("bad.f3d"), 16, &temp), None);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
