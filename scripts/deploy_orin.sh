#!/usr/bin/env bash
# Copy the git-tracked files of this workspace to the Orin: unitree@192.168.1.164:~/erdem_g1_ws, over the existing SSH master socket.
# Usage: scripts/deploy_orin.sh          dry run: shows the file list, changes nothing
#        scripts/deploy_orin.sh --go     real transfer (after the dry run list looks right)
#        scripts/deploy_orin.sh --list   print what would be sent; does not contact the Orin
# Sent: `git ls-files` plus the gitignored docker/vendor/*.zip and .secrets/zenoh_auth, only into ~/erdem_g1_ws, never with --delete. Nothing else on the Orin is touched (no dotfiles, no services).
set -euo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; cd "$WS"
SOCK="$HOME/.ssh/g1-orin.sock"; HOST="unitree@192.168.1.164"; DEST="erdem_g1_ws"
GO=0; [ "${1:-}" = "--go" ] && GO=1
LIST=0; [ "${1:-}" = "--list" ] && LIST=1
UNTRACKED="$(git ls-files --others --exclude-standard)"
[ -z "$UNTRACKED" ] || printf 'WARNING: untracked files are NOT sent (git add them):\n%s\n' "$UNTRACKED" >&2
[ $LIST = 1 ] || ssh -S "$SOCK" -O check "$HOST" 2>/dev/null || { echo "SSH master socket $SOCK is not open; open it first (it needs your password/session)." >&2; exit 1; }
git diff --quiet && git diff --cached --quiet || echo "WARNING: uncommitted changes: the working-tree versions of tracked files are sent."
shopt -s nullglob; VENDOR=(docker/vendor/*.zip); shopt -u nullglob
[ ${#VENDOR[@]} -gt 0 ] || echo "WARNING: no docker/vendor/*.zip: the Orin image build will fail (see docker/vendor/README.md)."
SECRET=.secrets/zenoh_auth
[ -f $SECRET ] || { echo "$SECRET missing (README 'Zenoh authentication')" >&2; exit 1; }
chmod 700 .secrets; chmod 600 $SECRET
file_list() { git ls-files -z; [ ${#VENDOR[@]} -eq 0 ] || printf '%s\0' "${VENDOR[@]}"; printf '%s\0' $SECRET; }
echo "tracked files: $(git ls-files | wc -l), vendor files: ${#VENDOR[@]} ${VENDOR[*]}, commit $(git rev-parse --short HEAD)"
[ $LIST = 0 ] || { file_list | tr '\0' '\n'; exit 0; }
RSYNC=(rsync -a -v --itemize-changes --from0 --files-from=- -e "ssh -S $SOCK" ./ "$HOST:$DEST/")
if [ $GO = 0 ]; then
  echo "== DRY RUN (nothing is changed): ${RSYNC[*]} --dry-run"
  file_list | "${RSYNC[@]}" --dry-run
  echo "== dry run done. Run scripts/deploy_orin.sh --go to transfer."
else
  ssh -S "$SOCK" "$HOST" "mkdir -p ~/$DEST"
  echo "== TRANSFER: ${RSYNC[*]}"
  file_list | "${RSYNC[@]}"
  ssh -S "$SOCK" "$HOST" "printf '%s\n' '$(git rev-parse HEAD) $(date -Is)' > ~/$DEST/.deployed_commit"
  echo "== done; ~/$DEST/.deployed_commit written"
fi
