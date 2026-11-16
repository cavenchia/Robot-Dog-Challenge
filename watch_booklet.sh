#!/usr/bin/env bash
# Daily check of the SUTD Legged Robot Challenge booklet.
# Runs from cron on the Raspberry Pi, inside a clone of this branch.
#  1. Gets every PDF in the shared booklet folder (rclone, signed in as an SUTD
#     account) or, if rclone isn't set up, the single shared link (curl).
#  2. Any PDF whose content is new is saved under versions/, turned into text,
#     and diffed against the previous version (diffs/).
#  3. Writes status.md (heartbeat, every run) and pushes to GitHub.
# A daily Claude check reads this branch and tells caven in plain words when
# something changed.
set -uo pipefail

DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$DIR"
[ -f config.sh ] && . ./config.sh

# Folder inside the rclone remote (after "Add shortcut to My files" in OneDrive).
RCLONE_FOLDER="${RCLONE_FOLDER:-sutd:SUTD_legged_robot_challenge_booklet_shared}"
SHARE_LINK="${SHARE_LINK:-https://sutdapac-my.sharepoint.com/:b:/r/personal/xueyan_oh_sutd_edu_sg/Documents/SUTD_legged_robot_challenge_booklet_shared/SUTD_Legged_Robot_Challenge_Booklet_2026_v5.1.pdf?d=w46eae923a45c472b89a9b227dd0ce5a7&csf=1&download=1&e=WCkwfj}"
BRANCH="${BRANCH:-claude/project-thread-7sniq8}"

NOW="$(date -u +%Y-%m-%dT%H:%MZ)"
DAY="$(date -u +%Y-%m-%d)"
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
mkdir -p versions diffs incoming_log
METHOD=""; ERR=""; CHANGES=()

git pull -q --rebase origin "$BRANCH" || ERR="git pull failed; "

# ---- 1. fetch ------------------------------------------------------------
if command -v rclone >/dev/null && rclone listremotes 2>/dev/null | grep -q "^${RCLONE_FOLDER%%:*}:"; then
  METHOD="rclone folder"
  if rclone lsf --format "pst" --separator " | " "$RCLONE_FOLDER" > "$TMP/listing.txt" 2>"$TMP/err"; then
    sort "$TMP/listing.txt" -o "$TMP/listing.txt"
    if [ -f listing.txt ] && ! cmp -s listing.txt "$TMP/listing.txt"; then
      CHANGES+=("folder listing changed (see diffs/${DAY}_listing.diff)")
      diff -u listing.txt "$TMP/listing.txt" > "diffs/${DAY}_listing.diff"
    fi
    cp "$TMP/listing.txt" listing.txt
    rclone copy "$RCLONE_FOLDER" "$TMP/in" --include "*.pdf" --include "*.PDF" 2>>"$TMP/err" \
      || ERR+="rclone copy failed: $(tail -c 300 "$TMP/err"); "
  else
    ERR+="rclone list failed (sign-in expired?): $(tail -c 300 "$TMP/err"); "
  fi
fi
if [ -z "$METHOD" ] || [ -z "$(ls -A "$TMP/in" 2>/dev/null)" ]; then
  METHOD="${METHOD:+$METHOD + }share link"
  mkdir -p "$TMP/in"
  NAME="$(echo "$SHARE_LINK" | sed -E 's#.*/([^/?]+\.pdf).*#\1#')"
  curl -sSL --max-time 120 -c "$TMP/cj" -b "$TMP/cj" -o "$TMP/in/$NAME" "$SHARE_LINK" 2>"$TMP/err" \
    || ERR+="curl failed: $(tail -c 200 "$TMP/err"); "
  if [ -f "$TMP/in/$NAME" ] && [ "$(head -c 4 "$TMP/in/$NAME")" != "%PDF" ]; then
    ERR+="share link returned a web page, not a PDF (SUTD sign-in needed: set up rclone); "
    rm -f "$TMP/in/$NAME"
  fi
fi

# ---- 2. compare -----------------------------------------------------------
for f in "$TMP"/in/*.pdf "$TMP"/in/*.PDF; do
  [ -f "$f" ] || continue
  sum="$(sha256sum "$f" | cut -c1-12)"
  grep -q "$sum" hashes.txt 2>/dev/null && continue   # seen before
  base="$(basename "$f" .pdf)"; base="${base%.PDF}"
  new="versions/${DAY}_${base}_${sum}"
  cp "$f" "$new.pdf"
  pdftotext -layout "$new.pdf" "$new.txt"
  prev="$(cat latest.txt 2>/dev/null)"
  if [ -n "$prev" ] && [ -f "$prev.txt" ]; then
    diff -u -w -B --label "$(basename "$prev")" --label "$(basename "$new")" "$prev.txt" "$new.txt" > "diffs/${DAY}_${base}.diff"
    CHANGES+=("new PDF content: $(basename "$f") (sha $sum), $(grep -c '^[-+][^-+]' "diffs/${DAY}_${base}.diff") changed lines vs $(basename "$prev")")
  else
    CHANGES+=("first copy saved: $(basename "$f") (sha $sum)")
  fi
  echo "$sum $DAY $(basename "$f")" >> hashes.txt
  echo "$new" > latest.txt
done

# ---- 3. record + push -----------------------------------------------------
{
  echo "# Booklet watch status"
  echo "last_run: $NOW"
  echo "method: $METHOD"
  echo "latest: $(cat latest.txt 2>/dev/null)"
  echo "errors: ${ERR:-none}"
  echo "changes_today: ${#CHANGES[@]}"
  for c in "${CHANGES[@]}"; do echo "- $c"; done
} > status.md
if [ ${#CHANGES[@]} -gt 0 ]; then
  { echo "## $NOW"; for c in "${CHANGES[@]}"; do echo "- $c"; done; echo; } >> CHANGELOG.md
fi
echo "$NOW ${#CHANGES[@]} changes ${ERR:+ERR: $ERR}" >> incoming_log/runs.log

git add -A
if [ ${#CHANGES[@]} -gt 0 ]; then MSG="Booklet changed $DAY"; else MSG="Booklet check $DAY: no change"; fi
git commit -qm "$MSG" && git push -q origin "HEAD:$BRANCH"
cat status.md
