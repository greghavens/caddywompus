# caddywompus

Read docs/GOALS.md before any scope, spec or design decision. In short: everything Fusion
does except its cloud features, on Linux, in one Rust codebase (assembler allowed where it
is the only way to reach the needed performance). Designs are built, saved, exported and rendered
locally, in files the user owns.

Publishing rules (this repository is public):
- Never commit the reference product's code, text, assets, or any reverse-engineering
  material or reference to it. Specs derived from studying Fusion are not published.
- Never commit personal data: no absolute home-directory paths, user names, machine names or
  emails. Use repo-relative paths or environment variables.

If private/AGENT_NOTES.md exists, read it too: it holds local maintainer notes that are never
committed.
