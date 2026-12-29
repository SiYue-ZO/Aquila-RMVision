#!/usr/bin/env bash
# Shared SSH options; credentials belong to ssh-agent/SSH prompts, never this file.
RDK_HOST="${RDK_HOST:-sunrise@192.168.6.109}"
RDK_PROJECT_DIR="${RDK_PROJECT_DIR:-/home/sunrise/sp_vision_rdk}"
SSH_OPTS=(-o ConnectTimeout=8)
if [[ -n "${SP_SSH_CONTROL:-}" ]]; then SSH_OPTS+=(-S "$SP_SSH_CONTROL"); fi
if [[ -n "${SP_SSH_CONTROL:-}" && ! "$SP_SSH_CONTROL" =~ ^/[a-zA-Z0-9_./-]+$ ]]; then
  echo 'SP_SSH_CONTROL must be an absolute socket path without spaces' >&2; exit 2
fi
[[ "$RDK_HOST" =~ ^[a-zA-Z0-9_.@:-]+$ ]] || { echo 'Invalid RDK_HOST' >&2; exit 2; }
[[ "$RDK_PROJECT_DIR" =~ ^/[a-zA-Z0-9_./-]+$ && "$RDK_PROJECT_DIR" != / ]] || {
  echo 'RDK_PROJECT_DIR must be a dedicated absolute path without spaces' >&2; exit 2;
}
[[ "/$RDK_PROJECT_DIR/" != *'/../'* && "$RDK_PROJECT_DIR" != /home && "$RDK_PROJECT_DIR" != /usr ]] || {
  echo 'RDK_PROJECT_DIR must not contain parent traversal or name a system directory' >&2; exit 2
}
