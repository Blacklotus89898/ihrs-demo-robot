# Sourced by the test scripts: gives this run its own shared-memory segments (ROBOT_NS, see
# segment_of in src/link.hpp), so that tests can run in parallel (ctest -j).
export ROBOT_NS="${ROBOT_NS:-t$$}"
# The segment of a topic in this run. Tools are given segments, not topics: other runs have
# the same topics (`ihrs topic pub` also takes a segment as the topic).
seg() { echo "/robot_${ROBOT_NS}_${1#/}"; }
mine() { ls /dev/shm | grep "^robot_${ROBOT_NS}_" || true; } # this run's segments
# Whether `ihrs topic list` output ($1) shows topic $2 with a live publisher in this run.
alive_in() { grep -Eq "^$2 .* alive +$(seg "$2")\$" <<<"$1"; }
