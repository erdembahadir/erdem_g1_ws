# Sourced by run_zenoh_laptop.sh and docker/run_zenoh_orin.sh. Zenoh usrpwd authentication without secrets in git or on a command line.
# Secrets file (gitignored, chmod 600): one line "user:password" (also the router's dictionary format).
# zenoh_auth_config <base.json5> <router|client> <secrets file|none> <out file> : writes base config + transport.auth to <out> (mode 600).
# "none" (tests only) copies the base config without credentials. The bridge prints its whole config at INFO: callers must use ZENOH_LOG_FILTER.
ZENOH_LOG_FILTER="info,zenoh_bridge_ros2dds=warn"
zenoh_auth_config() {
  local base="$1" role="$2" sec="$3" out="$4" line user pass auth
  ( umask 077; : > "$out" ) && chmod 600 "$out" || return 1
  if [ "$sec" = none ]; then cat "$base" > "$out"; return; fi
  [ -r "$sec" ] || { echo "zenoh auth: secrets file $sec missing (see README 'Zenoh authentication')" >&2; return 1; }
  IFS= read -r line < "$sec"; user="${line%%:*}"; pass="${line#*:}"
  [[ "$user" =~ ^[A-Za-z0-9_-]+$ && "$pass" =~ ^[A-Za-z0-9_-]{16,}$ ]] || { echo "zenoh auth: $sec must hold one line user:password ([A-Za-z0-9_-], password >= 16)" >&2; return 1; }
  case "$role" in
    router) auth="transport: { auth: { usrpwd: { dictionary_file: \"$(readlink -f "$sec")\" } } }," ;;
    client) auth="transport: { auth: { usrpwd: { user: \"$user\", password: \"$pass\" } } }," ;;
    *) return 1 ;;
  esac
  # insert right after the opening brace of the top-level object (first line that is exactly "{")
  local l done=0
  while IFS= read -r l; do printf '%s\n' "$l"; if [ $done = 0 ] && [ "$l" = "{" ]; then printf '  %s\n' "$auth"; done=1; fi; done < "$base" > "$out"
  grep -q 'usrpwd' "$out" || { echo "zenoh auth: could not insert credentials into $base" >&2; return 1; }
}
