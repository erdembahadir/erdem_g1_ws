#!/usr/bin/env bash
# Copy the git-tracked files of this workspace to the Orin: unitree@192.168.1.164:~/erdem_g1_ws, over the existing SSH master socket.
# Usage: scripts/deploy_orin.sh          dry run: shows the file list, changes nothing
#        scripts/deploy_orin.sh --go     real transfer (after the dry run list looks right)
# Only `git ls-files` are sent, only into ~/erdem_g1_ws, never with --delete. Nothing else on the Orin is touched (no dotfiles, no services).
set -euo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; cd "$WS"
SOCK="$HOME/.ssh/g1-orin.sock"; HOST="unitree@192.168.1.164"; DEST="erdem_g1_ws"
GO=0; [ "${1:-}" = "--go" ] && GO=1
ssh -S "$SOCK" -O check "$HOST" 2>/dev/null || { echo "SSH master socket $SOCK is not open; open it first (it needs your password/session)." >&2; exit 1; }
git diff --quiet && git diff --cached --quiet || echo "WARNING: uncommitted changes: the working-tree versions of tracked files are sent."
echo "tracked files: $(git ls-files | wc -l), commit $(git rev-parse --short HEAD)"
RSYNC=(rsync -a -v --itemize-changes --from0 --files-from=- -e "ssh -S $SOCK" ./ "$HOST:$DEST/")
if [ $GO = 0 ]; then
  echo "== DRY RUN (nothing is changed): ${RSYNC[*]} --dry-run"
  git ls-files -z | "${RSYNC[@]}" --dry-run
  echo "== dry run done. Run scripts/deploy_orin.sh --go to transfer."
else
  ssh -S "$SOCK" "$HOST" "mkdir -p ~/$DEST"
  echo "== TRANSFER: ${RSYNC[*]}"
  git ls-files -z | "${RSYNC[@]}"
  ssh -S "$SOCK" "$HOST" "printf '%s\n' '$(git rev-parse HEAD) $(date -Is)' > ~/$DEST/.deployed_commit"
  echo "== done; ~/$DEST/.deployed_commit written"
fi
