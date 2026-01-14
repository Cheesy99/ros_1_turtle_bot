#!/bin/bash
## Config
BAG_FILES=(
  "https://www.sim.informatik.tu-darmstadt.de/download/edu/gdr/tb_bagfiles/optimal_circle.bag"
  "https://www.sim.informatik.tu-darmstadt.de/download/edu/gdr/tb_bagfiles/close_real_ball.bag"
  "https://www.sim.informatik.tu-darmstadt.de/download/edu/gdr/tb_bagfiles/ball_occluded.bag"
  "https://www.sim.informatik.tu-darmstadt.de/download/edu/gdr/tb_bagfiles/ball_obstacle.bag"
  "https://www.sim.informatik.tu-darmstadt.de/download/edu/gdr/tb_bagfiles/ball_at_ball.bag"
)

SHA1_SUMS=(
  "0c0a6d86834eab2be14dbc8831388bfcea1d5907"
  "c4b627eb7562b6070ce793ca2138603c2c2ce338"
  "37459ca6eb519aaf6785cda78d684fbe5cbdc44f"
  "ac6e29b20e28fd489ce5cbfdbae29c0a5ff68d83"
  "3d52879c8a7d2d7caa37f4c829964465b19e1660"
)

SHA1_SUMS_DECOMPRESSED=(
  "b2ba7f5a777c90c47550f7bb22f687a457ad9d09"
  "6092590840de9d2c81d890a1c81a26b228f71998"
  "142ef225595f23d108c09b4cf6cd804aa487e362"
  "681400c81e0824eb4417d464db3bbb65263a4b82"
  "b8d27a9aecef1a4e0f0543327da07b4cd3626704"
)

## Script
# Define helpers for color output
RED='\033[0;31m'
GREEN='\033[0;32m'
ORANGE='\033[0;33m'
BLUE='\033[0;34m'
YELLOW='\033[1;33m'
NOCOLOR='\033[0m'

echo_info()
{
  echo -ne "${BLUE}"
  echo "$@"
  echo -ne "${NOCOLOR}"
}

echo_success()
{
  echo -ne "${GREEN}"
  echo "$@"
  echo -ne "${NOCOLOR}"
}

echo_warning()
{
  echo -ne "${ORANGE}"
  echo "$@"
  echo -ne "${NOCOLOR}"
}

echo_error()
{
  echo -ne "${RED}"
  echo "$@"
  echo -ne "${NOCOLOR}"
}
# Helper for prompt
promptYesNo()
{
  local USER_REPLY='invalid'
  while true; do
    echo -ne "${YELLOW}$1 (Y/n):${NOCOLOR}"
    read USER_REPLY
    if [ "$USER_REPLY" = 'y' ] || [ "$USER_REPLY" = 'Y' ]; then
      return 0
    fi
    if [ "$USER_REPLY" = 'n' ] || [ "$USER_REPLY" = 'N' ]; then
      return 1
    fi
    echo "I couldn't quite catch that. Can you repeat that please? (Only use 'y' or 'n')"
  done
}

check_sha1_sum() {
  if [[ "$(sha1sum "${1}" | cut -d' ' -f1)" == "${2}" ]]; then
    return 0
  fi
  return 1
}


# Enter directory of script
cd $(dirname "${BASH_SOURCE[0]}")

BAG_NAMES=()
for file in "${BAG_FILES[@]}"; do
  BAG_NAMES+=( ${file##*/})
done

for i in "${!BAG_FILES[@]}"; do
  echo_info ">>> Download ${BAG_NAMES[i]}"
  if [ -f "${BAG_NAMES[i]}" ]; then
    if check_sha1_sum "${BAG_NAMES[i]}" "${SHA1_SUMS_DECOMPRESSED[i]}"; then
      echo_success "${BAG_NAMES[i]} is already present and SHA1 sum checks out!"
      continue
    elif check_sha1_sum "${BAG_NAMES[i]}" "${SHA1_SUMS[i]}"; then
      echo "${BAG_NAMES[i]} found but is not decompressed. Decompressing..."
      rosbag decompress "${BAG_NAMES[i]}"
      if check_sha1_sum "${BAG_NAMES[i]}" "${SHA1_SUMS_DECOMPRESSED[i]}"; then
        echo_success "Decompressed successfully!"
        continue
      fi
    fi
    echo_warning "${BAG_NAMES[i]} is already present but the SHA1 sum differs from the expected!"
    echo_warning "SHA1 sum of file: "$(sha1sum "${BAG_NAMES[i]}" | cut -d' ' -f1)
    echo_warning "Expected SHA1 sum of downloaded file: ${SHA1_SUMS[i]}"
    echo_warning "Expected SHA1 sum of decompressed file: ${SHA1_SUMS_DECOMPRESSED[i]}"
    if ! promptYesNo "Do you want me to delete the file and download it again?"; then
      continue
    fi
    rm ${BAG_NAMES[i]}
  fi
  curl ${BAG_FILES[i]} > ${BAG_NAMES[i]}
  if [ ! -f "${BAG_NAMES[i]}" ]; then
    echo_error "Failed to download ${BAG_NAMES[i]} from ${BAG_FILES[i]}!"
    continue
  elif ! check_sha1_sum "${BAG_NAMES[i]}" "${SHA1_SUMS[i]}"; then
    echo_warning "Downloaded ${BAG_NAMES[i]} but SHA1 sum differs from expected sum! File may be corrupted!"
    echo_warning "Run me again to try again!"
    echo_warning "SHA1 sum of downloaded file: "$(sha1sum "${BAG_NAMES[i]}" | cut -d' ' -f1)
    echo_warning "Expected SHA1 sum: ${SHA1_SUMS[i]}"
  else
    echo_success "Downloaded ${BAG_NAMES[i]} successfully!"
  fi
  echo_info "Decompressing..."
  rosbag decompress "${BAG_NAMES[i]}"
  if check_sha1_sum "${BAG_NAMES[i]}" "${SHA1_SUMS_DECOMPRESSED[i]}"; then
    echo_success "Decompressed ${BAG_NAMES[i]} successfully!"
    rm "${BAG_NAMES[i]%%.bag}.orig.bag" >/dev/null 2>&1
  else
    echo_warning "Decompressed ${BAG_NAMES[i]} but SHA1 sum differs from expected sum! File may be corrupted!"
    echo_warning "Run me again to try again!"
    echo_warning "SHA1 sum of decompressed file: "$(sha1sum "${BAG_NAMES[i]}" | cut -d' ' -f1)
    echo_warning "Expected SHA1 sum: ${SHA1_SUMS_DECOMPRESSED[i]}"
  fi
done
