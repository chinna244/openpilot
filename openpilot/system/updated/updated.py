#!/usr/bin/env python3
import os
import re
import datetime
import subprocess
import shutil
import signal
import fcntl
import threading
import time
from collections import defaultdict
from pathlib import Path

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.time_helpers import system_time_valid
from openpilot.common.markdown import parse_markdown
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.common.hardware import AGNOS, HARDWARE
from openpilot.common.version import SP_BRANCH_MIGRATIONS

LOCK_FILE = os.getenv("UPDATER_LOCK_FILE", "/tmp/safe_staging_overlay.lock")
STAGING_ROOT = os.getenv("UPDATER_STAGING_ROOT", "/data/safe_staging")

OVERLAY_UPPER = os.path.join(STAGING_ROOT, "upper")
OVERLAY_METADATA = os.path.join(STAGING_ROOT, "metadata")
OVERLAY_MERGED = os.path.join(STAGING_ROOT, "merged")
FINALIZED = os.path.join(STAGING_ROOT, "finalized")

OVERLAY_INIT = Path(os.path.join(BASEDIR, ".overlay_init"))

# the build kept for Roll back, swapped in by launch_chffrplus.sh
PREVIOUS = os.getenv("UPDATER_PREVIOUS", "/data/openpilot_previous")

# Versions page (mici settings): recent commits of the target branch, any of which can be pinned as the update target
COMMIT_LIST_LEN = 15
# the first commit with the update controls; going to an older one leaves no way back but SSH
UPDATE_CONTROLS_COMMIT = "b15b994e94ebf14971c30b3caa8ff794db9e6196"

# do not allow to engage after this many hours onroad and this many routes
HOURS_NO_CONNECTIVITY_MAX = 27
ROUTES_NO_CONNECTIVITY_MAX = 84
# send an offroad prompt after this many hours onroad and this many routes
HOURS_NO_CONNECTIVITY_PROMPT = 23
ROUTES_NO_CONNECTIVITY_PROMPT = 80
from openpilot.sunnypilot.system.eps_flash.page import offroad_page_holds
from openpilot.sunnypilot.system.updated.connectivity import HOURS_NO_CONNECTIVITY_MAX, ROUTES_NO_CONNECTIVITY_MAX  # noqa: F811
from openpilot.sunnypilot.system.updated.connectivity import HOURS_NO_CONNECTIVITY_PROMPT, ROUTES_NO_CONNECTIVITY_PROMPT  # noqa: F811


class UserRequest:
  NONE = 0
  CHECK = 1
  FETCH = 2

class WaitTimeHelper:
  def __init__(self):
    self.ready_event = threading.Event()
    self.user_request = UserRequest.NONE
    signal.signal(signal.SIGHUP, self.update_now)
    signal.signal(signal.SIGUSR1, self.check_now)

  def update_now(self, signum: int, frame) -> None:
    cloudlog.info("caught SIGHUP, attempting to downloading update")
    self.user_request = UserRequest.FETCH
    self.ready_event.set()

  def check_now(self, signum: int, frame) -> None:
    cloudlog.info("caught SIGUSR1, checking for updates")
    self.user_request = UserRequest.CHECK
    self.ready_event.set()

  def sleep(self, t: float) -> None:
    self.ready_event.wait(timeout=t)

class UpdateRequest:
  NONE = 0
  CHECK = 1
  DOWNLOAD = 2
  INSTALL = 3
  ROLLBACK = 4
  CONFIRM = 5

def rollback_blocker() -> str:
  """Why launch_chffrplus.sh would refuse to roll back, or "" when it can."""
  if not os.path.isdir(PREVIOUS):
    return "no previous version"
  # LFS client off and LFS files left out: with it on, git status runs lfs.py on LFS files it sees as changed (the qrcode
  # .npz fixtures are committed raw but marked LFS), which rewrites objects in .git, and launch_chffrplus.sh then skips
  # every staged update as "modified"
  if run(["git", "--no-optional-locks", "-c", "filter.lfs.process=", "-c", "filter.lfs.required=false",
          "status", "--porcelain", "--untracked-files=no", "--", ".", ":(exclude,attr:filter=lfs)"], BASEDIR).strip():
    return "local changes on the device"
  if AGNOS:
    agnos = run(["bash", "-c", "unset AGNOS_VERSION && source launch_env.sh && echo -n $AGNOS_VERSION"], PREVIOUS).strip()
    if agnos != HARDWARE.get_os_version():
      return f"needs AGNOS {agnos}"
  return ""

# Install and Roll back reboot, so sunnylink asks for Confirm next (the web shows no confirmation of its own, and
# selecting the same option twice may send nothing while the page still shows it)
CONFIRM_S = 60.
armed: dict[str, float] = {}  # label of the armed request -> when it was selected

# the device never writes UpdateRequest back: sunnylink rejects a change when the device changed the value
# since the page loaded, so a reset to Ready made the next choice (Confirm) fail. A new choice is a change.
seen_request = UpdateRequest.NONE

def handle_update_request(params, wait_helper: WaitTimeHelper) -> None:
  """Acts when the Check / Download / Install / Roll back / Confirm choice in sunnylink changes."""
  global seen_request
  request = params.get("UpdateRequest", return_default=True)
  if request == seen_request:
    return
  seen_request = request
  if request == UpdateRequest.NONE:
    return
  cloudlog.info(f"update request {request}")

  def message(text: str) -> None:
    params.put("UpdaterCheckResult", f"{datetime.datetime.now(datetime.UTC):%b %d %H:%M} UTC: {text}", block=True)

  if request == UpdateRequest.CHECK:
    wait_helper.check_now(signal.SIGUSR1, None)
    return
  if request == UpdateRequest.DOWNLOAD:
    wait_helper.update_now(signal.SIGHUP, None)
    return

  if request == UpdateRequest.CONFIRM:
    label, armed_t = armed.popitem() if armed else ("", 0.)
    if not label or time.monotonic() - armed_t > CONFIRM_S:
      message("nothing to confirm, select Install or Roll back first")
      return
  elif request == UpdateRequest.INSTALL:
    label = "Install"
  elif request == UpdateRequest.ROLLBACK:
    label = "Roll back"
  else:
    return

  # checked again on Confirm: the state may have changed in the meantime
  if not params.get_bool("IsOffroad"):
    cloudlog.warning("ignoring install / roll back request while onroad")
  elif label == "Install" and not params.get_bool("UpdateAvailable"):
    message("nothing downloaded to install")
  elif label == "Roll back" and (blocker := rollback_blocker()):
    cloudlog.warning(f"not rolling back: {blocker}")
    message(f"roll back not possible: {blocker}")
  elif request != UpdateRequest.CONFIRM:
    armed.clear()
    armed[label] = time.monotonic()
    message(f"select Confirm within {CONFIRM_S:.0f} s to {label.lower()}, the device reboots")
  else:
    message(f"{label} confirmed, rebooting")
    if label == "Roll back":
      params.put_bool("UpdaterRollback", True, block=True)
    params.put_bool("DoReboot", True, block=True)

def check_result(updater, skip_commit: str | None) -> str:
  """What the last check found, kept after the state goes back to idle (sunnylink shows it)."""
  new_commit = updater.target_commit
  if updater.pinned_commit:
    latest = updater.branches[updater.target_branch]
    found = f"pinned to {new_commit[:7]}" + (", running it" if updater.up_to_date else "") + f" (latest {latest[:7]})"
  elif updater.up_to_date:
    found = "up to date"
  elif not new_commit:
    found = f"branch {updater.target_branch} not found"
  elif new_commit == skip_commit:
    found = f"{new_commit[:7]} available but rolled back, skipped"
  else:
    found = f"new version {new_commit[:7]} available"
  return f"{datetime.datetime.now(datetime.UTC):%b %d %H:%M} UTC: {found}"

def watch_update_requests(params, wait_helper: WaitTimeHelper) -> None:
  global seen_request
  seen_request = params.get("UpdateRequest", return_default=True)  # a choice left from before this start is not acted on
  disabled = params.get_bool("DisableUpdates")
  while True:
    try:
      handle_update_request(params, wait_helper)
      # wake the main loop out of its long sleep when DisableUpdates changes, so it applies right away
      if params.get_bool("DisableUpdates") != disabled:
        disabled = not disabled
        wait_helper.ready_event.set()
    except Exception:
      cloudlog.exception("update request failed")
    time.sleep(1)

def write_time_to_param(params, param) -> None:
  t = datetime.datetime.now(datetime.UTC).replace(tzinfo=None)
  params.put(param, t, block=True)

def run(cmd: list[str], cwd: str | None = None) -> str:
  return subprocess.check_output(cmd, cwd=cwd, stderr=subprocess.STDOUT, encoding='utf8')


def set_consistent_flag(consistent: bool) -> None:
  os.sync()
  consistent_file = Path(os.path.join(FINALIZED, ".overlay_consistent"))
  if consistent:
    consistent_file.touch()
  elif not consistent:
    consistent_file.unlink(missing_ok=True)
  os.sync()

def parse_release_notes(basedir: str) -> bytes:
  try:
    with open(os.path.join(basedir, "CHANGELOG.md"), "rb") as f:
      r = f.read().split(b'\n\n', 1)[0]  # Slice latest release notes
    try:
      return bytes(parse_markdown(r.decode("utf-8")), encoding="utf-8")
    except Exception:
      return r + b"\n"
  except FileNotFoundError:
    pass
  except Exception:
    cloudlog.exception("failed to parse release notes")
  return b""

def setup_git_options(cwd: str) -> None:
  # We sync FS object atimes (which NEOS doesn't use) and mtimes, but ctimes
  # are outside user control. Make sure Git is set up to ignore system ctimes,
  # because they change when we make hard links during finalize. Otherwise,
  # there is a lot of unnecessary churn. This appears to be a common need on
  # OSX as well: https://www.git-tower.com/blog/make-git-rebase-safe-on-osx/

  # We are using copytree to copy the directory, which also changes
  # inode numbers. Ignore those changes too.

  # Set protocol to the new version (default after git 2.26) to reduce data
  # usage on git fetch --dry-run from about 400KB to 18KB.
  git_cfg = [
    ("core.trustctime", "false"),
    ("core.checkStat", "minimal"),
    ("protocol.version", "2"),
    ("gc.auto", "0"),
    ("gc.autoDetach", "false"),
  ]
  for option, value in git_cfg:
    run(["git", "config", option, value], cwd)


def dismount_overlay() -> None:
  if os.path.ismount(OVERLAY_MERGED):
    cloudlog.info("unmounting existing overlay")
    run(["sudo", "umount", "-l", OVERLAY_MERGED])


def init_overlay() -> None:

  # Re-create the overlay if BASEDIR/.git has changed since we created the overlay
  if OVERLAY_INIT.is_file() and os.path.ismount(OVERLAY_MERGED):
    git_dir_path = os.path.join(BASEDIR, ".git")
    new_files = run(["find", git_dir_path, "-newer", str(OVERLAY_INIT)])
    if not len(new_files.splitlines()):
      # A valid overlay already exists
      return
    else:
      cloudlog.info(".git directory changed, recreating overlay")

  cloudlog.info("preparing new safe staging area")

  params = Params()
  params.put_bool("UpdateAvailable", False, block=True)
  set_consistent_flag(False)
  dismount_overlay()
  run(["sudo", "rm", "-rf", STAGING_ROOT])
  if os.path.isdir(STAGING_ROOT):
    shutil.rmtree(STAGING_ROOT)

  for dirname in [STAGING_ROOT, OVERLAY_UPPER, OVERLAY_METADATA, OVERLAY_MERGED]:
    os.mkdir(dirname, 0o755)

  if os.lstat(BASEDIR).st_dev != os.lstat(OVERLAY_MERGED).st_dev:
    raise RuntimeError("base and overlay merge directories are on different filesystems; not valid for overlay FS!")

  # Leave a timestamped canary in BASEDIR to check at startup. The device clock
  # should be correct by the time we get here. If the init file disappears, or
  # critical mtimes in BASEDIR are newer than .overlay_init, continue.sh can
  # assume that BASEDIR has used for local development or otherwise modified,
  # and skips the update activation attempt.
  consistent_file = Path(os.path.join(BASEDIR, ".overlay_consistent"))
  if consistent_file.is_file():
    consistent_file.unlink()
  OVERLAY_INIT.touch()

  os.sync()
  overlay_opts = f"lowerdir={BASEDIR},upperdir={OVERLAY_UPPER},workdir={OVERLAY_METADATA}"

  mount_cmd = ["mount", "-t", "overlay", "-o", overlay_opts, "none", OVERLAY_MERGED]
  run(["sudo"] + mount_cmd)
  run(["sudo", "chmod", "755", os.path.join(OVERLAY_METADATA, "work")])

  git_diff = run(["git", "diff", "--submodule=diff"], OVERLAY_MERGED)
  params.put("GitDiff", git_diff, block=True)
  cloudlog.info(f"git diff output:\n{git_diff}")


def finalize_update() -> None:
  """Take the current OverlayFS merged view and finalize a copy outside of
  OverlayFS, ready to be swapped-in at BASEDIR. Copy using shutil.copytree"""

  # Remove the update ready flag and any old updates
  cloudlog.info("creating finalized version of the overlay")
  set_consistent_flag(False)

  # Copy the merged overlay view and set the update ready flag
  if os.path.exists(FINALIZED):
    shutil.rmtree(FINALIZED)
  shutil.copytree(OVERLAY_MERGED, FINALIZED, symlinks=True)

  run(["git", "reset", "--hard"], FINALIZED)
  run(["git", "submodule", "foreach", "--recursive", "git", "reset", "--hard"], FINALIZED)

  set_consistent_flag(True)
  cloudlog.info("done finalizing overlay")


def handle_agnos_update() -> None:
  from openpilot.common.hardware.comma.agnos import AGNOS_MANIFEST_FILE, AGNOS_TICI_MANIFEST_FILE, flash_agnos_update, get_target_slot_number

  cur_version = HARDWARE.get_os_version()
  updated_version = run(["bash", "-c", r"unset AGNOS_VERSION && source launch_env.sh && \
                          echo -n $AGNOS_VERSION"], OVERLAY_MERGED).strip()

  cloudlog.info(f"AGNOS version check: {cur_version} vs {updated_version}")
  if cur_version == updated_version:
    return

  # prevent an openpilot getting swapped in with a mismatched or partially downloaded agnos
  set_consistent_flag(False)

  cloudlog.info(f"Beginning background installation for AGNOS {updated_version}")

  manifest_file = AGNOS_TICI_MANIFEST_FILE if HARDWARE.get_device_type() == "tici" else AGNOS_MANIFEST_FILE
  manifest_path = os.path.join(OVERLAY_MERGED, manifest_file)
  if not os.path.isfile(manifest_path):  # releases before the openpilot/ move
    manifest_path = os.path.join(OVERLAY_MERGED, "system/hardware/tici/agnos.json")
  target_slot_number = get_target_slot_number()
  flash_agnos_update(manifest_path, target_slot_number, cloudlog)


class Updater:
  def __init__(self):
    self.params = Params()
    self.branches = defaultdict(str)
    self._has_internet: bool = False

  @property
  def has_internet(self) -> bool:
    return self._has_internet

  @property
  def target_branch(self) -> str:
    b: str | None = self.params.get("UpdaterTargetBranch")
    if b is None:
      b = self.get_branch(BASEDIR)
    b = SP_BRANCH_MIGRATIONS.get((HARDWARE.get_device_type(), b), b)
    return b

  @property
  def update_ready(self) -> bool:
    consistent_file = Path(os.path.join(FINALIZED, ".overlay_consistent"))
    if consistent_file.is_file():
      # compare against the staged copy, not the remote: a staged copy of the running version is no update
      hash_mismatch = self.get_commit_hash(BASEDIR) != self.get_commit_hash(FINALIZED)
      branch_mismatch = self.get_branch(BASEDIR) != self.get_branch(FINALIZED)
      on_target_branch = self.get_branch(FINALIZED) == self.target_branch
      # A fetch stages a copy even when up to date, so a new remote commit alone doesn't mean it was downloaded
      staged_mismatch = self.get_commit_hash(BASEDIR) != self.get_commit_hash(FINALIZED)
      return (((hash_mismatch and staged_mismatch) or branch_mismatch) and on_target_branch)
    return False

  @property
  def pinned_commit(self) -> str:
    """A commit chosen on the Versions page, "" to follow the branch's latest."""
    return self.params.get("UpdaterTargetCommit") or ""

  @property
  def target_commit(self) -> str:
    """What updating goes to: the pinned commit, else the target branch's latest (check_for_update fills branches)."""
    return self.pinned_commit or self.branches[self.target_branch]

  @property
  def up_to_date(self) -> bool:
    """The running version is the update target."""
    return self.get_branch(BASEDIR) == self.target_branch and self.get_commit_hash(BASEDIR) == self.target_commit

  @property
  def update_available(self) -> bool:
    if os.path.isdir(OVERLAY_MERGED) and len(self.branches) > 0:
      hash_mismatch = self.get_commit_hash(OVERLAY_MERGED) != self.target_commit
      branch_mismatch = self.get_branch(OVERLAY_MERGED) != self.target_branch
      return hash_mismatch or branch_mismatch
    return False

  def get_branch(self, path: str) -> str:
    return run(["git", "rev-parse", "--abbrev-ref", "HEAD"], path).rstrip()

  def get_commit_hash(self, path: str = OVERLAY_MERGED) -> str:
    return run(["git", "rev-parse", "HEAD"], path).rstrip()

  def set_params(self, update_success: bool, failed_count: int, exception: str | None) -> None:
    self.params.put("UpdateFailedCount", failed_count, block=True)
    self.params.put("UpdaterTargetBranch", self.target_branch, block=True)

    self.params.put_bool("UpdaterFetchAvailable", self.update_available, block=True)
    if len(self.branches):
      self.params.put("UpdaterAvailableBranches", ','.join(self.branches.keys()), block=True)

    last_uptime_onroad = self.params.get("UptimeOnroad", return_default=True)
    last_route_count = self.params.get("RouteCount", return_default=True)
    if update_success:
      self.params.put("LastUpdateTime", datetime.datetime.now(datetime.UTC).replace(tzinfo=None), block=True)
      self.params.put("LastUpdateUptimeOnroad", last_uptime_onroad, block=True)
      self.params.put("LastUpdateRouteCount", last_route_count, block=True)
    else:
      last_uptime_onroad = self.params.get("LastUpdateUptimeOnroad", return_default=True)
      last_route_count = self.params.get("LastUpdateRouteCount", return_default=True)

    if exception is None:
      self.params.remove("LastUpdateException")
    else:
      self.params.put("LastUpdateException", exception, block=True)

    # Write out current and new version info
    def get_description(basedir: str) -> str:
      if not os.path.exists(basedir):
        return ""

      version = ""
      branch = ""
      commit = ""
      commit_date = ""
      try:
        branch = self.get_branch(basedir)
        commit = self.get_commit_hash(basedir)[:7]
        with open(os.path.join(basedir, "openpilot", "sunnypilot", "common", "version.h")) as f:
          version = f.read().split('"')[1]

        commit_unix_ts = run(["git", "show", "-s", "--format=%ct", "HEAD"], basedir).rstrip()
        dt = datetime.datetime.fromtimestamp(int(commit_unix_ts))
        commit_date = dt.strftime("%b %d")
      except Exception:
        cloudlog.exception("updater.get_description")
      return f"{version} / {branch} / {commit} / {commit_date}"
    self.params.put("UpdaterCurrentDescription", get_description(BASEDIR), block=True)
    self.params.put("UpdaterCurrentReleaseNotes", parse_release_notes(BASEDIR), block=True)
    self.params.put("UpdaterNewDescription", get_description(FINALIZED), block=True)
    self.params.put("UpdaterNewReleaseNotes", parse_release_notes(FINALIZED), block=True)
    self.params.put_bool("UpdateAvailable", self.update_ready, block=True)

    # Roll back status: the running build drove clean (proven.py), and what Roll back would go to
    proven = self.params.get("UpdaterProvenCommit")
    self.params.put("UpdaterCurrentProven", "proven good" if proven and proven == self.get_commit_hash(BASEDIR) else "not proven yet", block=True)
    previous = get_description(PREVIOUS)
    if previous:
      previous += " (unproven)" if os.path.isfile(f"{PREVIOUS}_unproven") else " (proven good)"
      if blocker := rollback_blocker():
        previous += f" - not possible: {blocker}"
    self.params.put("UpdaterRollbackDescription", previous or "none", block=True)

    # Handle user prompt
    for alert in ("Offroad_UpdateFailed", "Offroad_ConnectivityNeeded", "Offroad_ConnectivityNeededPrompt"):
      set_offroad_alert(alert, False)

    dt_uptime_onroad = (self.params.get("UptimeOnroad", return_default=True) - last_uptime_onroad) / (60*60)
    dt_route_count = self.params.get("RouteCount", return_default=True) - last_route_count
    if failed_count > 15 and exception is not None and self.has_internet:
      set_offroad_alert("Offroad_UpdateFailed", True)
    elif failed_count > 0:
      if dt_uptime_onroad > HOURS_NO_CONNECTIVITY_MAX and dt_route_count > ROUTES_NO_CONNECTIVITY_MAX:
        set_offroad_alert("Offroad_ConnectivityNeeded", True)
      elif dt_uptime_onroad > HOURS_NO_CONNECTIVITY_PROMPT and dt_route_count > ROUTES_NO_CONNECTIVITY_PROMPT:
        remaining = max(round(HOURS_NO_CONNECTIVITY_MAX - dt_uptime_onroad), 1)
        set_offroad_alert("Offroad_ConnectivityNeededPrompt", True, extra_text=f"{remaining} hour{'' if remaining == 1 else 's'}")

  def check_for_update(self) -> None:
    cloudlog.info("checking for updates")

    excluded_branches = ('release2', 'release2-staging')

    try:
      run(["git", "ls-remote", "origin", "HEAD"], OVERLAY_MERGED)
      self._has_internet = True
    except subprocess.CalledProcessError:
      self._has_internet = False

    setup_git_options(OVERLAY_MERGED)
    output = run(["git", "ls-remote", "--heads"], OVERLAY_MERGED)

    self.branches.clear()
    for line in output.split('\n'):
      ls_remotes_re = r'(?P<commit_sha>\b[0-9a-f]{5,40}\b)(\s+)(refs\/heads\/)(?P<branch_name>.*$)'
      x = re.fullmatch(ls_remotes_re, line.strip())
      if x is not None and x.group('branch_name') not in excluded_branches:
        self.branches[x.group('branch_name')] = x.group('commit_sha')

    cur_branch = self.get_branch(OVERLAY_MERGED)
    cur_commit = self.get_commit_hash(OVERLAY_MERGED)
    new_branch = self.target_branch
    new_commit = self.branches[new_branch]
    if (cur_branch, cur_commit) != (new_branch, new_commit):
      cloudlog.info(f"update available, {cur_branch} ({str(cur_commit)[:7]}) -> {new_branch} ({str(new_commit)[:7]})")
    else:
      cloudlog.info(f"up to date on {cur_branch} ({str(cur_commit)[:7]})")

    try:
      self.params.put("UpdaterCommitList", self.commit_list(), block=True)
    except Exception:
      cloudlog.exception("updater.commit_list")

  def commit_list(self) -> list[dict]:
    """The target branch's recent commits for the Versions page: fetches only objects, checks nothing out."""
    branch = self.target_branch
    run(["git", "fetch", "origin", branch], OVERLAY_MERGED)
    log = run(["git", "log", f"-{COMMIT_LIST_LEN}", "--format=%H%x1f%ct%x1f%s", "FETCH_HEAD"], OVERLAY_MERGED)
    # a pin from another branch (the target branch changed) would check out the wrong history: follow the branch again
    pinned = self.pinned_commit
    if pinned and subprocess.run(["git", "merge-base", "--is-ancestor", pinned, "FETCH_HEAD"], cwd=OVERLAY_MERGED,
                                 capture_output=True).returncode != 0:
      cloudlog.warning(f"pinned commit {pinned[:7]} is not on {branch}, following its latest")
      self.params.remove("UpdaterTargetCommit")
    commits = []
    for line in log.splitlines():
      sha, ts, title = line.split("\x1f", 2)
      has_controls = subprocess.run(["git", "merge-base", "--is-ancestor", UPDATE_CONTROLS_COMMIT, sha], cwd=OVERLAY_MERGED,
                                    capture_output=True).returncode == 0
      commits.append({"sha": sha, "date": datetime.datetime.fromtimestamp(int(ts)).strftime("%b %d"), "title": title,
                      "update_controls": has_controls})
    return commits

  def fetch_update(self) -> None:
    cloudlog.info("attempting git fetch inside staging overlay")

    self.params.put("UpdaterState", "downloading...", block=True)

    # TODO: cleanly interrupt this and invalidate old update
    set_consistent_flag(False)
    self.params.put_bool("UpdateAvailable", False, block=True)

    setup_git_options(OVERLAY_MERGED)

    run(["git", "config", "--replace-all", "remote.origin.fetch", "+refs/heads/*:refs/remotes/origin/*"], OVERLAY_MERGED)

    branch = self.target_branch
    git_fetch_output = run(["git", "fetch", "origin", branch], OVERLAY_MERGED)
    cloudlog.info("git fetch success: %s", git_fetch_output)

    cloudlog.info("git reset in progress")
    # Check out without running the installed LFS client, the new checkout installs its own below
    nolfs = ["-c", "filter.lfs.process=", "-c", "filter.lfs.required=false", "-c", "core.hooksPath=/dev/null"]
    # a commit pinned on the Versions page, else the branch's latest
    target = self.pinned_commit or "FETCH_HEAD"
    cmds = [
      ["git", *nolfs, "checkout", "--force", "--no-recurse-submodules", "-B", branch, target],
      ["git", "branch", "--set-upstream-to", f"origin/{branch}"],
      ["git", *nolfs, "reset", "--hard"],
      ["git", "clean", "-xdff"],
      ["git", "submodule", "sync"],
      # Shallow, so a switch from a prebuilt (no submodules) doesn't clone their full history
      ["git", "submodule", "update", "--init", "--recursive", "--depth", "1"],
      ["git", "submodule", "foreach", "--recursive", "git", "reset", "--hard"],
    ]
    r = [run(cmd, OVERLAY_MERGED) for cmd in cmds]
    cloudlog.info("git reset success: %s", '\n'.join(r))

    # Only checkouts with LFS files need a client, so release updates don't depend on git-lfs
    if run(["git", "ls-files", ":(attr:filter=lfs)"], OVERLAY_MERGED):
      lfs = os.path.join(OVERLAY_MERGED, "tools/lfs.sh")
      run([lfs, "pull"] if os.path.isfile(lfs) else ["git", "lfs", "pull"], OVERLAY_MERGED)

    # TODO: show agnos download progress
    if AGNOS:
      handle_agnos_update()

    # Create the finalized, ready-to-swap update; not under a page that holds the device offroad (EPS firmware,
    # radar race): the copy's disk load delays the page's heartbeat past its timeout
    while offroad_page_holds(self.params, time.monotonic()):
      time.sleep(5)
    self.params.put("UpdaterState", "finalizing update...", block=True)
    finalize_update()
    cloudlog.info("finalize success!")


def main() -> None:
  # own process group, so manager also stops git gc's children
  os.setpgrp()
  params = Params()

  with open(LOCK_FILE, 'w') as ov_lock_fd:
    try:
      fcntl.flock(ov_lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as e:
      raise RuntimeError("couldn't get overlay lock; is another instance running?") from e

    # Check if we just performed an update
    if Path(os.path.join(STAGING_ROOT, "old_openpilot")).is_dir():
      cloudlog.event("update installed")

    if not params.get("InstallDate"):
      t = datetime.datetime.now(datetime.UTC).replace(tzinfo=None)
      params.put("InstallDate", t, block=True)

    updater = Updater()
    update_failed_count = 0 # TODO: Load from param?
    wait_helper = WaitTimeHelper()
    threading.Thread(target=watch_update_requests, args=(params, wait_helper), daemon=True).start()

    # invalidate old finalized update
    set_consistent_flag(False)

    # set initial state
    params.put("UpdaterState", "idle", block=True)

    # Run the update loop
    first_run = True
    disabled = False
    while True:
      wait_helper.ready_event.clear()

      # DisableUpdates is read every loop, so turning it off or on needs no reboot
      if params.get_bool("DisableUpdates"):
        if not disabled:
          cloudlog.warning("updates are disabled by the DisableUpdates param")
          set_consistent_flag(False)
          params.put_bool("UpdateAvailable", False, block=True)
          params.put_bool("UpdaterFetchAvailable", False, block=True)
          params.put("UpdateFailedCount", 0, block=True)
          for alert in ("Offroad_UpdateFailed", "Offroad_ConnectivityNeeded", "Offroad_ConnectivityNeededPrompt"):
            set_offroad_alert(alert, False)
          params.put("UpdaterState", "updates disabled", block=True)
          disabled = True
        wait_helper.user_request = UserRequest.NONE
        wait_helper.sleep(10)
        continue
      if disabled:
        disabled = first_run = False
        params.put("UpdaterState", "idle", block=True)

      # Attempt an update
      exception = None
      try:
        # ensure we have some params written soon after startup
        updater.set_params(False, update_failed_count, exception)

        # init_overlay stamps .overlay_init with the clock, and a C4 boots with its clock at the AGNOS build date until
        # NTP, the cell network or GPS sets it: a stamp from that clock makes launch_chffrplus.sh skip the staged update
        if not system_time_valid():
          wait_helper.sleep(10)
          continue

        # TODO: reuse overlay from previous updated instance if it looks clean
        init_overlay()

        if first_run:
          first_run = False
          wait_helper.sleep(60)
          continue

        if offroad_page_holds(params, time.monotonic()):   # see fetch_update
          wait_helper.sleep(10)
          continue

        update_failed_count += 1

        # check for update
        params.put("UpdaterState", "checking...", block=True)
        updater.check_for_update()
        params.put("UpdaterCheckResult", check_result(updater, params.get("UpdaterSkipCommit")), block=True)

        # download update
        last_fetch = params.get("UpdaterLastFetchTime")
        timed_out = last_fetch is None or (datetime.datetime.now(datetime.UTC).replace(tzinfo=None) - last_fetch > datetime.timedelta(days=3))
        user_requested_fetch = wait_helper.user_request == UserRequest.FETCH
        if params.get_bool("NetworkMetered") and not timed_out and not user_requested_fetch:
          cloudlog.info("skipping fetch, connection metered")
        elif wait_helper.user_request == UserRequest.CHECK:
          cloudlog.info("skipping fetch, only checking")
        elif not user_requested_fetch and updater.target_commit == params.get("UpdaterSkipCommit"):
          cloudlog.info("skipping fetch, this commit was rolled back")
        elif not user_requested_fetch and updater.up_to_date:
          # a staged copy of what is running would only reboot into the same version and rebuild it
          cloudlog.info("skipping fetch, already running the latest version")
          set_consistent_flag(False)
        else:
          updater.fetch_update()
          write_time_to_param(params, "UpdaterLastFetchTime")
        update_failed_count = 0
      except subprocess.CalledProcessError as e:
        cloudlog.event(
          "update process failed",
          cmd=e.cmd,
          output=e.output,
          returncode=e.returncode
        )
        exception = f"command failed: {e.cmd}\n{e.output}"
        OVERLAY_INIT.unlink(missing_ok=True)
      except Exception as e:
        cloudlog.exception("uncaught updated exception, shouldn't happen")
        exception = str(e)
        OVERLAY_INIT.unlink(missing_ok=True)

      try:
        if exception is not None:
          params.put("UpdaterCheckResult", f"{datetime.datetime.now(datetime.UTC):%b %d %H:%M} UTC: update failed, will retry", block=True)
        params.put("UpdaterState", "idle", block=True)
        update_successful = (update_failed_count == 0)
        updater.set_params(update_successful, update_failed_count, exception)
      except Exception:
        cloudlog.exception("uncaught updated exception while setting params, shouldn't happen")

      # infrequent attempts if we successfully updated recently
      wait_helper.user_request = UserRequest.NONE
      wait_helper.sleep(5*60 if update_failed_count > 0 else 1.5*60*60)


if __name__ == "__main__":
  main()
