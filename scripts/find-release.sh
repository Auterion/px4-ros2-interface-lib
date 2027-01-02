#! /bin/bash
# Find the next release of the library.
#
# Without a branch, take the newest PX4 version, which px4_msgs has a tag vX.Y.Z
# for. If this repository has no release for X.Y yet, the next one is X.Y.0.
# With a branch, it is the next patch release of that branch, or its first one.
# The very first release needs a branch, so that merging the workflow publishes nothing.
#
# The result is printed and, when running in GitHub Actions, written to
# $GITHUB_OUTPUT as `branch=release/X.Y`, `commit=...`, `version=X.Y.Z` and
# `px4_msgs=X.Y.Z`, `px4_msgs_commit=...`. They are missing when there is nothing to release.
#
# Usage: scripts/find-release.sh [release/X.Y]
#
# Environment:
#   PX4_MSGS_URL  px4_msgs remote to read the PX4 versions from
#   LIB_REMOTE    remote of this repository (default: origin)
set -euo pipefail

PX4_MSGS_URL="${PX4_MSGS_URL:-https://github.com/PX4/px4_msgs.git}"
LIB_REMOTE="${LIB_REMOTE:-origin}"

# Print a line, in GitHub Actions also on the page of the run
say() {
  echo "$1" | tee -a "${GITHUB_STEP_SUMMARY:-/dev/null}"
}

# Print the newest X.Y.Z that a remote has a tag for, e.g. with the pattern v1.18.*
newest() {
  git ls-remote --tags "$1" "refs/tags/$2" |
    sed -n 's|^.*refs/tags/v\([0-9][0-9]*\.[0-9][0-9]*\.[0-9][0-9]*\)$|\1|p' |
    sort -V | tail -n 1
}

branch="${1:-}"
if [ -z "$branch" ]; then
  released="$(newest "$LIB_REMOTE" 'v*')"
  if [ -z "$released" ]; then
    say "There is no release vX.Y.Z yet. Start the first one by hand, with the name of the branch"
    exit 0
  fi
  px4="$(newest "$PX4_MSGS_URL" 'v*')"
  branch="release/${px4%.*}"
fi
if [[ ! "$branch" =~ ^release/[0-9]+\.[0-9]+$ ]] ||
  ! commit="$(git ls-remote --exit-code --heads "$LIB_REMOTE" "refs/heads/$branch" | cut -f 1)"; then
  echo "::error::There is no release branch $branch"
  exit 1
fi

last="$(newest "$LIB_REMOTE" "v${branch#release/}.*")"
if [ -z "$last" ]; then
  version="${branch#release/}.0"
elif [ -n "${1:-}" ]; then
  version="${last%.*}.$((${last##*.} + 1))"
else
  say "Nothing to release, $branch has v$last"
  exit 0
fi

px4_msgs="$(newest "$PX4_MSGS_URL" "v${version%.*}.*")"
if [ -z "$px4_msgs" ]; then
  echo "::error::px4_msgs has no release for PX4 ${version%.*}"
  exit 1
fi

# Resolve the tag once for all test and package jobs. An annotated tag has a second
# entry ending in ^{} with the commit it points to.
tag="refs/tags/v$px4_msgs"
px4_msgs_commit="$(git ls-remote --exit-code --tags "$PX4_MSGS_URL" "$tag" "$tag^{}" |
  LC_ALL=C sort -k2 | tail -n 1 | cut -f 1)"

say "Next release is $version from $branch ($commit), with px4_msgs $px4_msgs ($px4_msgs_commit)"
if [ -n "${GITHUB_OUTPUT:-}" ]; then
  {
    echo "branch=$branch"
    echo "commit=$commit"
    echo "version=$version"
    echo "px4_msgs=$px4_msgs"
    echo "px4_msgs_commit=$px4_msgs_commit"
  } >> "$GITHUB_OUTPUT"
fi
