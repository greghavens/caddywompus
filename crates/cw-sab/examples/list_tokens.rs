//! Prints the header and the token stream of binary body streams, one token per line.
//!
//! Usage: `list_tokens <file>...`. A file ending in `.f3d` is opened as a design archive and
//! every `.smb`/`.smbh` member in it is listed; any other file is listed as a stream.

use std::io::{self, BufWriter, Write};

use cw_sab::{Header, Token, Tokenizer};

fn list(name: &str, data: &[u8], out: &mut impl Write) -> io::Result<()> {
    writeln!(out, "== {name} ({} bytes)", data.len())?;
    let (header, start) = match Header::parse(data) {
        Ok(h) => h,
        Err(e) => return writeln!(out, "error: {e}"),
    };
    writeln!(out, "{header:?}")?;
    let mut t = Tokenizer::at(data, start, header.format());
    loop {
        let offset = t.offset();
        match t.next_token() {
            Ok(Some(token)) => match token {
                Token::Ident(n) => writeln!(out, "{offset}\tIdent {}", n.escape_ascii())?,
                Token::SubIdent(n) => writeln!(out, "{offset}\tSubIdent {}", n.escape_ascii())?,
                other => writeln!(out, "{offset}\t{other:?}")?,
            },
            Ok(None) => return Ok(()),
            Err(e) => return writeln!(out, "error: {e}"),
        }
    }
}

fn main() -> io::Result<()> {
    let mut out = BufWriter::new(io::stdout().lock());
    for path in std::env::args().skip(1) {
        let data = std::fs::read(&path)?;
        if !path.ends_with(".f3d") {
            list(&path, &data, &mut out)?;
            continue;
        }
        let archive = cw_zip::ZipArchive::new(&data).map_err(io::Error::from)?;
        for entry in archive.entries() {
            let Some(name) = entry.name() else { continue };
            if name.ends_with(".smb") || name.ends_with(".smbh") {
                let member = archive.read(entry).map_err(io::Error::from)?;
                list(&format!("{path}:{name}"), &member, &mut out)?;
            }
        }
    }
    out.flush()
}
