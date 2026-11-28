---
name: tower-mac-sync
description: >-
  Safely synchronize this repository between Windows Tower and macOS via GitHub.
  Use at the start or end of a work session, or whenever the user asks to sync,
  pull, commit, or push between machines.
---

# Tower ↔ Mac Safe Git Sync

## Start-of-Session Pull
1. Run `git status -sb` and `git fetch --prune`.
2. If the working tree is clean and behind remote, run `git pull --rebase`.
3. If local uncommitted changes exist, show `git diff --stat` and ask the user whether to stash, commit, or inspect before rebasing.

## End-of-Session Push
1. Verify no ignored or oversized binary files (>10 MB) are staged: `git status -sb`.
2. Run fast local checks if code changed (e.g., `pytest` in `ai_service/` or `ctest` in `vision_cpp/build/`).
3. Stage intended files cleanly (`git add ...`), draft a concise conventional commit message (`feat:`, `fix:`, `exp:`, `docs:`), commit, and run `git push`.
4. Report the short commit hash and confirm the working tree is completely clean for the other machine.
