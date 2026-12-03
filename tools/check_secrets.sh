#!/usr/bin/env bash
# Checks that no password is in a Git-tracked file. Run before pushing: bash tools/check_secrets.sh
set -u
found=0
for label in "Wi-Fi password" "MQTT password" "MQTT username"; do
  read -r -s -p "$label (Enter to skip): " value </dev/tty; echo
  [ -z "$value" ] && continue
  if git grep -n -I -F -e "$value" -- . ; then
    echo "FOUND the $label in a tracked file (see above). Remove it before you push."
    found=1
  fi
done
if git grep -n -I -e 'setInsecure' -- 'src/*' 'include/*' ; then
  echo "FOUND setInsecure(): the broker certificate must be verified."
  found=1
fi
[ $found -eq 0 ] && echo "OK: no credentials found in tracked files."
exit $found
