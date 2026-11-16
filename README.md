# Booklet watch

This branch only holds the daily check of the SUTD Legged Robot Challenge booklet
(it shares no history with the robot code). caven's Raspberry Pi runs
`watch_booklet.sh` once a day and pushes here; Claude reads `status.md` each
morning and messages caven in the project only when something changed.

- `versions/` every distinct PDF seen, plus its text (`pdftotext -layout`). Baseline: v5 of 14 Nov.
- `diffs/` text diff of each new version against the previous one; `*_listing.diff` when files in the shared folder appear, vanish or change.
- `status.md` result of the last run (heartbeat). `CHANGELOG.md` one entry per change. `hashes.txt` content hashes already seen.

Why the Pi: the cloud sandbox can't reach sharepoint.com, and the link most
likely needs SUTD sign-in.

## Pi setup (once, about 15 minutes)

1. Packages
   ```bash
   sudo apt update && sudo apt install -y git poppler-utils curl
   curl https://rclone.org/install.sh | sudo bash      # apt's rclone is too old
   ```
2. GitHub deploy key (write access to this repo only)
   ```bash
   ssh-keygen -t ed25519 -f ~/.ssh/booklet_watch -N "" -C booklet-watch-pi
   cat ~/.ssh/booklet_watch.pub
   cat >> ~/.ssh/config <<'EOF'
   Host github-booklet
     HostName github.com
     User git
     IdentityFile ~/.ssh/booklet_watch
     IdentitiesOnly yes
   EOF
   ```
   Paste the `.pub` line into GitHub: repo Settings > Deploy keys > Add deploy key, tick **Allow write access**.
3. Clone this branch
   ```bash
   git clone --single-branch -b claude/project-thread-7sniq8 git@github-booklet:cavenchia/Robot-Dog-Challenge.git ~/booklet-watch
   cd ~/booklet-watch && git config user.name "booklet-watch-pi" && git config user.email "booklet-watch@localhost"
   ```
4. SUTD OneDrive access (lets the script see the whole shared folder, so a v5.2 or v6 file is caught too)
   - In a browser signed in to SUTD, open the booklet link, go up to the folder
     `SUTD_legged_robot_challenge_booklet_shared`, and click **Add shortcut to My files**.
   - On the Pi: `rclone config` > `n` > name `sutd` > storage `onedrive` > leave client_id/secret blank >
     region `global` > advanced `n` > auto config `n`.
   - It prints a `rclone authorize "onedrive"` command. Run that on the laptop
     (download rclone.exe for Windows from rclone.org), sign in with the SUTD account,
     and paste the token it prints back into the Pi.
   - Choose `onedrive` (OneDrive Personal or Business), pick the drive it offers, confirm.
   - Test: `rclone lsf sutd:SUTD_legged_robot_challenge_booklet_shared` should list the PDF.
   - If SUTD shows "Need admin approval", skip this step: the script then tries the plain link,
     and `status.md` will say whether that works without sign-in.
5. First run (shows v5 vs v5.1 straight away)
   ```bash
   ~/booklet-watch/watch_booklet.sh
   ```
6. Daily at 07:40 Pi time
   ```bash
   (crontab -l 2>/dev/null; echo '40 7 * * * $HOME/booklet-watch/watch_booklet.sh >> $HOME/booklet-watch.log 2>&1') | crontab -
   ```

Settings can be overridden in `config.sh` next to the script (`RCLONE_FOLDER`, `SHARE_LINK`).
Stop after the competition: `crontab -e` and delete the line.
