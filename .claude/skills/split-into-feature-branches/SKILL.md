---
name: split-into-feature-branches
description: Sort recently added work (uncommitted files, unpushed commits, mixed branches, in all worktrees) into one git branch per feature, with correct authors and proof that nothing was lost. Use whenever the developer wants recent work split up, sorted, untangled or cleaned up into feature branches, asks whether every branch holds only one feature, wants to know what is not on a branch yet, or wants a mixed branch prepared for separate pull requests, even if the word "split" is not used. Not for committing one finished change or for syncing the fork.
allowed-tools: Bash, Read, Write, Edit, Grep, Glob
---

# Split recent work into feature branches

The result is a set of branches that can each be reviewed and merged for one reason. Work goes in five steps. Steps 1 and 2 change nothing; wait for approval before step 3.

`split.py` below means `.claude/skills/split-into-feature-branches/scripts/split.py`.

## 1. Take stock

```bash
git remote -v
git fetch --all --prune
split.py inventory              # or --since "3 days ago", if the user named a period
```

"Recently added" means everything uncommitted or not on any remote, unless the user names a period. Branches that are already pushed can be mixed too: include them if the user means those, or if new work belongs to them.

Read the actual diffs, not just file names and commit titles. One commit or one file often holds two features.

Leave out, and say so:
- worktrees another session or person is working in. If it isn't clear whose a worktree is, ask.
- worktrees a running program reads from (check before touching any file there)
- generated files, results, weights, large data and anything that looks like a secret. Assume that the fork is public.

## 2. Propose the split

Group by **why a change exists**, not by where it lies or which folder happened to be open. The test: if a reviewer rejected this branch, should that change disappear too? If not, it belongs elsewhere. A fix found while building a feature is its own topic, even if it touches the same file.

- **Existing branch or new one:** look for a branch that already holds the feature first. If a fix corrects something in an unmerged pull request, name both options (into that branch, or its own on top) and recommend one.
- **Base:** the branch the finished work will be merged into, normally `main` of the repository the pull request will go to. A fork can have several upstreams; ask if it isn't clear which one a feature belongs to. If a feature needs another unmerged feature, build it on that branch, and only if it really needs it: try whether it applies and passes without.
- **Demos:** a demo that needs no new feature gets a branch of its own. One that needs a single feature goes onto that feature's branch. One that needs several gets its own branch that merges them. Feature branches never contain demo code.
- **Tests and docs** go with the code they are about.
- **Authors:** check `git log --format='%h %an %s'` and where the code came from. A teammate's work keeps them as the author, also when it was copied in without its history. If it can't be told, ask; don't guess.
- **Names:** `<package>-<feature>`, such as `robokudo-keypoint-tracking`. The name says what the branch does.

Show a table, with order of dependency from top to bottom:

| Branch | New? | What it does | Builds on | Commits and files | Author |
|---|---|---|---|---|---|

Below it, list what stays where it is and why, what you are unsure about, and any existing branch that would change. End with one question asking for approval of the split. If the user hasn't asked for a push, say that the branches stay local.

Moving something off a branch that is already pushed means rewriting it, or reverting it with a new commit. Rewriting and deleting need their own explicit yes, with the branch named; check first whether an open pull request or someone else's branch uses it.

## 3. Save the current state

```bash
split.py snapshot WORKTREE --name before-split-YYYYMMDD/WORKTREE_NAME
```

Do this for every worktree with uncommitted changes that takes part. It stores the files as they are without touching them, and is what step 5 compares with. Read which files it did **not** save. For a branch that will be rewritten or deleted, also keep its tip: `git update-ref refs/archive/before-split-YYYYMMDD/BRANCH BRANCH`.

Don't use `git stash`: stashes are shared by all worktrees, and other people's work is in there.

## 4. Build the branches

Work in a new worktree per branch in the scratchpad and leave the original files alone until step 5 has passed:

```bash
git worktree add -b BRANCH FOLDER BASE --no-track
```

- Whole commits: `git cherry-pick -x` keeps the author. Leave `-x` out if the original will never be pushed, since the reference would lead nowhere.
- Whole files: `git checkout refs/archive/... -- PATH`. This takes the file's *whole* content, so only use it if the file is the same in the base and in the source's own base. Otherwise, apply the difference.
- Parts of a file: write the wanted hunks into a patch and use `git apply --3way`. `git add -p` doesn't work here because it is interactive.
- Another person's work without history: `git commit --author="Name <address>"` with the name and address from their own commits.

Follow `AGENTS.md` for code and commits, above all its rules on who the author is. Match the style of the recent commit titles.

The pre-commit hooks must use the worktree's own packages; otherwise they rewrite `AGENTS.md`. Put the worktree and its `src` folders first on `PYTHONPATH`, as `run_tests.sh` of the `run-tests` skill does. If the formatter changes files, add them and commit again. Skipping a hook needs the user's yes.

## 5. Prove it

**Nothing lost:** with all branches merged, the result must equal the saved state.

```bash
split.py check --base BASE --source refs/archive/before-split-... BRANCH...
```

`BASE` is the commit the source started from. If the branches start from a newer one, upstream's changes show up as differences too; then compare `git diff BASE SOURCE` with the branches' own diffs for the files concerned. Explain every remaining difference: formatting by the hook is fine, a missing line isn't.

**Each branch stands alone:** a file that was only imported from another branch is the usual mistake, and `check` can't see it. Run the tests for each branch in its own worktree with the `run-tests` skill, one after another. For a demo that takes long, at least import it, and say that it wasn't run.

**One feature each:** read `git diff BASE...BRANCH --stat` for every branch once more as a reviewer would. Look at branches that existed before as well. Don't report the split as complete while one still mixes two features; name it.

**Authors:** `git log --format='%h %an <%ae> %s' BASE..BRANCH`.

## 6. Push and clean up

Push only if the user asked for or approved it, only to the fork, one branch per command, after reading `git remote -v` in full:

```bash
git push -u FORK BRANCH
git ls-remote FORK BRANCH     # must show the local commit
```

Open no pull requests unless asked. Offer to remove the now duplicated uncommitted changes from the original worktrees, but only after step 5 passed, and keep the archive refs.

Report the final table with branch, purpose, base, tests and pushed or local. Then list what was left out, what is still mixed, and the archive refs for undoing it.
