# agent instructions

Ports of ROS packages and systems on [Hypha](https://github.com/sdig-vit-petrik/Hypha). CI is `.github/workflows/ports.yml`, which runs `scripts/test-all.sh`; run the same script for what you changed (`scripts/test-all.sh <port>`).

## Tree

Commit code, config, tests, and a `UPSTREAM.md` per port (provenance, licence, edits to the upstream). No agent process files: reports, triage notes, metrics, briefs. Findings about Hypha go to issues in the Hypha repository.

## Issues

- One issue per deliverable, with a "Done when" line.
- The pull request that finishes an issue says `Closes #N` in its body, so the issue closes on merge. `Refs #N` is for a pull request that only advances it.
- A part left over gets a comment on the issue, or its own issue, before the pull request merges.

## Pull requests

- Open the pull request as a draft (`gh pr create --draft`) as soon as the branch has something to show, and mark it ready (`gh pr ready`) when the work is done and its checks have passed. Whatever is not a draft may be merged at any moment.
- Everything worth keeping is pushed with a pull request: no work stays only in a local branch, a worktree or an uncommitted tree. A draft states what is left to do.
- A stacked pull request names its base ("Stacked on #N") and the merge order. Merge in that order, base first; a pull request merged into another pull request's branch never reaches main once the base has merged.

## After a merge

- Pull main, delete the merged branches (remote and local) and their worktrees.
- Close the issues the pull request did not close, with a comment naming the pull request that did the work.
