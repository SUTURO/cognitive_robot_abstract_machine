#!/usr/bin/env python3
"""
Take stock of new work, save it, and check that a split into branches lost nothing::

    split.py inventory [--since DATE]                 list what is new in all worktrees
    split.py snapshot [WORKTREE] --name NAME          save a worktree, uncommitted files
                                                      included, as refs/archive/NAME
    split.py check --base REF --source REF BRANCH...  compare the merged branches with
                                                      the source

No command changes a branch, an index or a working file, and none pushes.
"""

from __future__ import annotations

import argparse
import logging
import os
import shutil
import subprocess
import sys
import tempfile
from collections import Counter
from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

logger = logging.getLogger(__name__)

# %% names


class Command(StrEnum):
    """
    The commands of this script.
    """

    INVENTORY = "inventory"
    """
    List what is uncommitted or on no remote.
    """

    SNAPSHOT = "snapshot"
    """
    Save a worktree as it is.
    """

    CHECK = "check"
    """
    Compare the merged branches with the source of the split.
    """


class WorktreeAttribute(StrEnum):
    """
    The attributes ``git worktree list --porcelain`` prints of a worktree.
    """

    FOLDER = "worktree"
    """
    Where the worktree lies.
    """

    HEAD = "HEAD"
    """
    The commit that is checked out.
    """

    BRANCH = "branch"
    """
    The full reference name of the branch, absent for a detached worktree.
    """

    BARE = "bare"
    """
    Present for a repository without working files.
    """


# %% git


@dataclass(kw_only=True)
class GitFolder:
    """
    A folder git commands run in.
    """

    folder: Path
    """
    The folder.
    """

    environment: dict[str, str] = field(default_factory=dict)
    """
    Variables git gets in addition to those of this process.
    """

    def run_git(self, *arguments: str) -> str:
        """
        :param arguments: The arguments of the git command, which has to succeed.
        :return: What it printed.
        """
        return subprocess.run(
            ["git", "-C", str(self.folder), *arguments],
            stdout=subprocess.PIPE,
            text=True,
            errors="surrogateescape",
            check=True,
            env={**os.environ, **self.environment},
        ).stdout

    def list_lines(self, *arguments: str) -> list[str]:
        """
        :param arguments: The arguments of the git command.
        :return: The lines it printed, without empty ones.
        """
        return [line for line in self.run_git(*arguments).splitlines() if line]


# %% worktrees


@dataclass(kw_only=True)
class SkippedFile:
    """
    An untracked file a snapshot leaves out.
    """

    path: str
    """
    The file, relative to its worktree.
    """

    reason: str
    """
    Why it is left out.
    """


@dataclass(kw_only=True)
class UntrackedFiles:
    """
    The untracked files of a worktree that are not ignored.
    """

    saved: list[str] = field(default_factory=list)
    """
    The files a snapshot contains.
    """

    skipped: list[SkippedFile] = field(default_factory=list)
    """
    The files a snapshot leaves out.
    """


@dataclass(kw_only=True)
class Worktree:
    """
    A checked out worktree of the repository.
    """

    folder: Path
    """
    Where it lies.
    """

    head: str
    """
    The commit that is checked out.
    """

    branch: str | None
    """
    The branch that is checked out; none for a detached worktree.
    """

    largest_saved_file: int = 5_000_000
    """
    The size in bytes from which an untracked file is left out of a snapshot.
    """

    @property
    def git(self) -> GitFolder:
        """
        Git, run in this worktree.
        """
        return GitFolder(folder=self.folder)

    def find_untracked_files(self) -> UntrackedFiles:
        """
        :return: The untracked files, sorted by whether a snapshot contains them.
        """
        found = UntrackedFiles()
        listed = self.git.run_git("ls-files", "--others", "--exclude-standard", "-z")
        for path in filter(None, listed.split("\0")):
            file = self.folder / path
            if path.endswith("/"):
                found.skipped.append(
                    SkippedFile(path=path, reason="a git repository of its own")
                )
            elif (
                not file.is_symlink() and file.stat().st_size > self.largest_saved_file
            ):
                megabytes = file.stat().st_size / 1e6
                found.skipped.append(
                    SkippedFile(path=path, reason=f"{megabytes:.0f} MB")
                )
            else:
                found.saved.append(path)
        return found


# %% splitting


@dataclass(kw_only=True)
class SplitRepository:
    """
    A repository whose recent work is split into branches.
    """

    git: GitFolder
    """
    Git, run anywhere in the repository.
    """

    def list_worktrees(self) -> list[Worktree]:
        """
        :return: The worktrees that have files, of every session and person.
        """
        listed = self.git.run_git("worktree", "list", "--porcelain").strip()
        worktrees = []
        for block in listed.split("\n\n"):
            attributes = {
                key: value
                for key, _, value in (
                    line.partition(" ") for line in block.splitlines()
                )
            }
            folder = Path(attributes[WorktreeAttribute.FOLDER])
            if WorktreeAttribute.BARE in attributes or not folder.is_dir():
                continue
            branch = attributes.get(WorktreeAttribute.BRANCH)
            worktrees.append(
                Worktree(
                    folder=folder,
                    head=attributes[WorktreeAttribute.HEAD],
                    branch=branch and branch.removeprefix("refs/heads/"),
                )
            )
        return worktrees

    # %% inventory

    def log_uncommitted_changes(self) -> None:
        """
        List the changed and untracked files of every worktree, and the stashes.
        """
        logger.info("# Uncommitted changes")
        for worktree in self.list_worktrees():
            changed = worktree.git.list_lines("diff", "HEAD", "--name-status")
            untracked = worktree.find_untracked_files()
            lines = [
                *changed,
                *(f"??\t{path}" for path in untracked.saved),
                *(
                    f"not saved by a snapshot: {file.path} ({file.reason})"
                    for file in untracked.skipped
                ),
            ]
            if lines:
                logger.info(
                    "\n%s [%s]", worktree.folder, worktree.branch or "no branch"
                )
                logger.info("  %s", "\n  ".join(lines))
        stashes = self.git.list_lines("stash", "list")
        if stashes:
            logger.info("\nStashes, shared by all worktrees:")
            logger.info("  %s", "\n  ".join(stashes))

    def log_unpushed_commits(self, *, since: str | None) -> None:
        """
        List the commits that are on no remote, each below the first branch it is on.

        :param since: The date the listed commits start from, in any form git reads.
        """
        logger.info("\n# Commits that are on no remote")
        tips = {
            branch: branch
            for branch in self.git.list_lines(
                "for-each-ref", "--format=%(refname:short)", "refs/heads"
            )
        }
        tips |= {
            worktree.head: f"{worktree.folder} (no branch)"
            for worktree in self.list_worktrees()
            if worktree.branch is None
        }
        period = [f"--since={since}"] if since else []
        first_seen_on: dict[str, str] = {}
        for tip, name in tips.items():
            commits = self.git.list_lines(
                "log",
                "--format=%h%x09%ad%x09%an%x09%s",
                "--date=short",
                *period,
                tip,
                "--not",
                "--remotes",
            )
            if commits:
                logger.info("\n%s", name)
            for commit in commits:
                sha = commit.split("\t")[0]
                if sha in first_seen_on:
                    logger.info("  %s also on %s", sha, first_seen_on[sha])
                    continue
                first_seen_on[sha] = name
                logger.info(
                    "  %s\t[%s]", commit, self.summarize_changed_folders(sha=sha)
                )

    def summarize_changed_folders(self, *, sha: str) -> str:
        """
        :param sha: The commit to look at.
        :return: The top-level folders the commit changes, with their number of files.
        """
        files = self.git.list_lines("show", "--format=", "--name-only", sha)
        counts = Counter(
            path.split("/")[0] if "/" in path else "(top level)" for path in files
        )
        return ", ".join(f"{name} {count}" for name, count in counts.most_common())

    # %% snapshot

    def save_snapshot(self, *, name: str) -> str:
        """
        Commit the state of the worktree git runs in to an archive reference, leaving
        its files and its index as they are. Fails if the reference exists.

        :param name: The name of the reference below ``refs/archive/``.
        :return: The commit.
        """
        folder = Path(self.git.run_git("rev-parse", "--show-toplevel").strip())
        head = self.git.run_git("rev-parse", "HEAD").strip()
        worktree = Worktree(folder=folder, head=head, branch=None)
        untracked = worktree.find_untracked_files()
        tree = self.write_tree(worktree=worktree, untracked_files=untracked.saved)
        message = f"State of {folder} before splitting"
        commit = self.git.run_git(
            "commit-tree", tree, "-p", head, "-m", message
        ).strip()
        reference = f"refs/archive/{name}"
        # the empty old value makes git refuse to overwrite an existing reference
        self.git.run_git("update-ref", reference, commit, "")
        saved = self.git.list_lines("diff", "--name-only", head, commit)
        logger.info("%s = %s, %s uncommitted files", reference, commit[:10], len(saved))
        for file in untracked.skipped:
            logger.warning("  not saved: %s (%s)", file.path, file.reason)
        return commit

    @staticmethod
    def write_tree(*, worktree: Worktree, untracked_files: list[str]) -> str:
        """
        :param worktree: The worktree to store the files of.
        :param untracked_files: The untracked files to store as well.
        :return: The tree object holding the files as they are now.
        """
        index_path = worktree.git.run_git(
            "rev-parse", "--path-format=absolute", "--git-path", "index"
        ).strip()
        with tempfile.TemporaryDirectory() as scratch:
            index = Path(scratch) / "index"
            # starting from the real index keeps files that were added but not committed
            shutil.copy(index_path, index)
            git = GitFolder(
                folder=worktree.folder, environment={"GIT_INDEX_FILE": str(index)}
            )
            git.run_git("add", "--update")
            if untracked_files:
                listing = Path(scratch) / "untracked_files"
                listing.write_bytes(b"\0".join(map(os.fsencode, untracked_files)))
                git.run_git(
                    "--literal-pathspecs",
                    "add",
                    f"--pathspec-from-file={listing}",
                    "--pathspec-file-nul",
                )
            return git.run_git("write-tree").strip()

    # %% check

    def merge_branches(self, *, base: str, branches: list[str]) -> str:
        """
        :param base: The revision to merge into.
        :param branches: The branches to merge, which must not conflict.
        :return: A commit on no branch that holds all of them.
        """
        merged = self.git.run_git("rev-parse", f"{base}^{{commit}}").strip()
        for branch in branches:
            logger.info("merging %s", branch)
            tree = self.git.run_git(
                "merge-tree", "--write-tree", merged, branch
            ).strip()
            merged = self.git.run_git(
                "commit-tree", tree, "-p", merged, "-p", branch, "-m", "check"
            ).strip()
        return merged

    def find_differences(
        self, *, base: str, source: str, branches: list[str]
    ) -> list[str]:
        """
        :param base: The revision the source started from.
        :param source: The revision that was split.
        :param branches: The branches it was split into.
        :return: What differs between the merged branches and the source, one file a
            line.
        """
        merged = self.merge_branches(base=base, branches=branches)
        return self.git.list_lines("diff", "--stat=200", merged, source)


# %% command line


def parse_command_line() -> argparse.Namespace:
    """
    :return: The command and its options.
    """
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    commands = parser.add_subparsers(dest="command", required=True)
    inventory = commands.add_parser(Command.INVENTORY)
    inventory.add_argument("--since", help="such as 2026-01-31 or '3 days ago'")
    snapshot = commands.add_parser(Command.SNAPSHOT)
    snapshot.add_argument("worktree", nargs="?", type=Path, default=Path("."))
    snapshot.add_argument("--name", required=True)
    check = commands.add_parser(Command.CHECK)
    check.add_argument("--base", required=True)
    check.add_argument("--source", required=True)
    check.add_argument("branches", nargs="+")
    return parser.parse_args()


def main() -> None:
    """
    Run the command the command line names.
    """
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    arguments = parse_command_line()
    repository = SplitRepository(git=GitFolder(folder=Path(".")))
    match arguments.command:
        case Command.INVENTORY:
            repository.log_uncommitted_changes()
            repository.log_unpushed_commits(since=arguments.since)
        case Command.SNAPSHOT:
            worktree = SplitRepository(git=GitFolder(folder=arguments.worktree))
            worktree.save_snapshot(name=arguments.name)
        case Command.CHECK:
            differences = repository.find_differences(
                base=arguments.base,
                source=arguments.source,
                branches=arguments.branches,
            )
            if differences:
                logger.info("From the merged branches to the source:")
                sys.exit("\n".join(differences))
            logger.info("No difference: every change is on a branch, none was added")


if __name__ == "__main__":
    main()
