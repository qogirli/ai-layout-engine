#!/usr/bin/env bash
# Put result folders on top of a branch of the private data repository without touching the working tree or HEAD.
# usage: publish_results.sh DATA_DIR BRANCH MESSAGE PATH...
#   PATH: only the folders this job owns (relative to DATA_DIR). A folder of another job exists here in the state of the checkout and
#   would revert what that job pushed since.
# Why not "git commit + git pull --rebase": that needs a clean working tree, and the setup step copies the engine code over tracked files
# of the data checkout (12-05 16:24: four jobs lost their results to "cannot pull with rebase: You have unstaged changes").
# This builds the commit in a temporary index on top of origin/BRANCH and pushes it, retrying when another job pushed first, so it
# is also safe in the middle of a run (the pipeline publishes after every stage).
set -u
data=$1; branch=$2; message=$3; shift 3
cd "$data" || exit 1
git config user.name "ai-layout-engine actions"; git config user.email "actions@users.noreply.github.com"
existing=(); for path in "$@"; do [ -e "$path" ] && existing+=("$path"); done
[ ${#existing[@]} -gt 0 ] || { echo "no results"; exit 0; }
for attempt in 1 2 3 4 5 6; do
    if git fetch -q origin "$branch"; then
        index=$(mktemp -u); export GIT_INDEX_FILE=$index
        git read-tree "origin/$branch" && git add -A -f -- "${existing[@]}"
        tree=$(git write-tree); unset GIT_INDEX_FILE; rm -f "$index"
        if [ -n "$tree" ] && [ "$tree" = "$(git rev-parse "origin/$branch^{tree}")" ]; then echo "nothing new"; exit 0; fi
        if [ -n "$tree" ]; then
            commit=$(git commit-tree "$tree" -p "origin/$branch" -m "$message")
            git push -q origin "$commit:refs/heads/$branch" && exit 0
        fi
    fi
    sleep $((attempt * 7))
done
exit 1
