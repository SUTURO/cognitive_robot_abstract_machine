"""
Tests that a split of recent work into branches loses nothing.
"""

from __future__ import annotations

import subprocess
from collections.abc import Iterator
from pathlib import Path
from types import ModuleType

import pytest

from .conftest import SkillFolder, import_script

# %% a repository with uncommitted work


@pytest.fixture
def split() -> Iterator[ModuleType]:
    """
    The script.
    """
    skill = SkillFolder.SPLIT_INTO_FEATURE_BRANCHES
    with import_script(skill=skill, module_name="split") as module:
        yield module


@pytest.fixture
def repository(split: ModuleType, tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    """
    A repository on ``main`` with a changed, an added and an untracked file.
    """
    for role in ("AUTHOR", "COMMITTER"):
        monkeypatch.setenv(f"GIT_{role}_NAME", "Test")
        monkeypatch.setenv(f"GIT_{role}_EMAIL", "test@example.org")
    git = split.GitFolder(folder=tmp_path)
    git.run_git("init", "--quiet", "--initial-branch=main")
    (tmp_path / "changed.txt").write_text("before\n")
    git.run_git("add", ".")
    git.run_git("commit", "--quiet", "-m", "start")
    (tmp_path / "changed.txt").write_text("after\n")
    (tmp_path / "added.txt").write_text("added\n")
    git.run_git("add", "added.txt")
    (tmp_path / "untracked file.txt").write_text("untracked\n")
    return split.SplitRepository(git=git)


def commit_branch(*, repository, branch: str, source: str, paths: list[str]) -> None:
    """
    Commit files of the source to a new branch, leaving the working files alone.
    """
    folder = repository.git.folder
    worktree = folder.with_name(f"{folder.name}_{branch}")
    repository.git.run_git("worktree", "add", "-q", "-b", branch, str(worktree), "main")
    git = type(repository.git)(folder=worktree)
    git.run_git("checkout", source, "--", *paths)
    git.run_git("commit", "--quiet", "-m", branch)


# %% snapshots


def test_a_snapshot_holds_every_uncommitted_file(repository):
    commit = repository.save_snapshot(name="before")

    saved = repository.git.list_lines("diff", "--name-only", "main", commit)
    assert saved == ["added.txt", "changed.txt", "untracked file.txt"]


def test_a_snapshot_leaves_the_worktree_as_it_is(repository):
    status = repository.git.run_git("status", "--porcelain")

    repository.save_snapshot(name="before")

    assert repository.git.run_git("status", "--porcelain") == status


def test_a_snapshot_never_replaces_another(repository):
    commit = repository.save_snapshot(name="before")
    (repository.git.folder / "changed.txt").write_text("later\n")

    with pytest.raises(subprocess.CalledProcessError):
        repository.save_snapshot(name="before")

    assert repository.git.run_git("rev-parse", "refs/archive/before").strip() == commit


def test_a_large_untracked_file_is_skipped(split: ModuleType, repository):
    worktree = split.Worktree(
        folder=repository.git.folder, head="main", branch=None, largest_saved_file=3
    )

    untracked = worktree.find_untracked_files()

    assert [file.path for file in untracked.skipped] == ["untracked file.txt"]


# %% checking a split


def test_a_complete_split_differs_in_nothing(repository):
    source = repository.save_snapshot(name="before")
    commit_branch(
        repository=repository, branch="one", source=source, paths=["changed.txt"]
    )
    commit_branch(
        repository=repository,
        branch="two",
        source=source,
        paths=["added.txt", "untracked file.txt"],
    )

    differences = repository.find_differences(
        base="main", source=source, branches=["one", "two"]
    )

    assert differences == []


def test_a_forgotten_file_is_found(repository):
    source = repository.save_snapshot(name="before")
    commit_branch(
        repository=repository,
        branch="one",
        source=source,
        paths=["changed.txt", "untracked file.txt"],
    )

    file_line, _ = repository.find_differences(
        base="main", source=source, branches=["one"]
    )

    assert file_line.split()[0] == "added.txt"
