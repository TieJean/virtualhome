"""Pack and install the STARBench data archives. Run with --help for options.

Install zstandard and huggingface_hub. Downloading needs no Unity, ROS, or
model runtime. A single bag can be installed with:

  python starbench_hf.py download ./data --bag scene4_134e5fdd2ccdea8b

Use --memory-only to omit the four large image streams. The task bundle
always contains the complete, unmodified official index. A full download
can be resumed. Existing extracted files must agree byte for byte.
"""

import argparse
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import sys
import tarfile
import tempfile

import zstandard as zstd

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "demo" / "pose_replay"))
from dataset import BAG, CAPTIONS, EMBEDDINGS, STREAMS, TASK, TASK_DIRS, all_tasks, fixed_files, recordings

DEFAULT_REPO = "TieJean/starbench"
PARTS = ("tasks", "recordings", "captions", "embeddings", "frames")
MAX_MEMBER = 64 << 20
MAX_ARCHIVE = 4 << 30
TASK_BUNDLE = "tasks/starbench_tasks.tar.zst"


@dataclass(frozen=True)
class Bundle:
    part: str
    bag: str = ""

    def __post_init__(self):
        valid = not self.bag if self.part == "tasks" else BAG.fullmatch(self.bag)
        if self.part not in PARTS or not valid:
            raise ValueError(f"Unexpected bundle {self.part!r}, {self.bag!r}")

    @property
    def remote(self):
        if self.part == "tasks":
            return TASK_BUNDLE
        return f"{self.part}/{self.bag.split('_')[0]}/{self.bag}.tar.zst"

    @property
    def prefix(self):
        return "starbench_tasks/" if not self.bag else f"starbench_data/{self.bag}/0/"

    def allowed(self, path):
        if not path.startswith(self.prefix):
            return False
        name = path[len(self.prefix) :]
        if self.part == "tasks":
            folder, _, file = name.partition("/")
            return name == "tasks_summary.csv" or (
                folder in TASK_DIRS and file.endswith(".json") and bool(TASK.fullmatch(file[:-5]))
            )
        if self.part == "frames":
            match = re.fullmatch(r"Action_[0-9]{4}_0_([a-z_.]+)", name)
            return bool(match and match[1] in STREAMS)
        return name in self.names()

    def names(self):
        return {"recordings": fixed_files(self.bag), "captions": CAPTIONS, "embeddings": EMBEDDINGS}[
            self.part
        ]

    def sources(self, build, tasks, roster):
        if self.part == "tasks":
            paths = [tasks / "tasks_summary.csv"] + [p for p, _, _ in all_tasks(tasks, roster)]
            files = {self.prefix + p.relative_to(tasks).as_posix(): p for p in paths}
        else:
            folder = build / "recordings" / self.bag / "0"
            if self.part == "frames":
                ids = json.loads((folder / "poses.json").read_text())["frames"]
                names = [f"Action_{k}_0_{s}" for k in sorted(ids) for s in STREAMS]
            else:
                names = self.names()
            files = {self.prefix + n: folder / n for n in names}
        for key, path in files.items():
            if (
                not self.allowed(key)
                or path.is_symlink()
                or not path.is_file()
                or not 0 < path.stat().st_size <= MAX_MEMBER
            ):
                raise ValueError(f"Unexpected source {path}")
        return files

    def check_names(self, names):
        if not names:
            raise ValueError("Empty archive")
        plain = {k[len(self.prefix) :] for k in names}
        if self.part == "tasks":
            good = len(plain) == 444 and "tasks_summary.csv" in plain
        elif self.part == "frames":
            ids = {name.split("_")[1] for name in plain}
            good = "0000" in ids and len(plain) == len(ids) * len(STREAMS)
        else:
            good = plain == set(self.names())
        if not good:
            raise ValueError(f"Incomplete archive {self.remote}")


def create_archive(path, sources):
    """Normalize the tar headers, without changing any source file's bytes."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=path.parent) as scratch:
        tmp = Path(scratch) / "data"
        compressor = zstd.ZstdCompressor(level=3, write_checksum=True)
        with tmp.open("wb") as f, compressor.stream_writer(f) as stream:
            with tarfile.open(mode="w|", fileobj=stream, format=tarfile.USTAR_FORMAT) as tar:
                for name, source in sorted(sources.items()):
                    header = tarfile.TarInfo(name)
                    header.size = source.stat().st_size
                    header.mode = 0o644
                    with source.open("rb") as src:
                        tar.addfile(header, src)
        tmp.replace(path)


def put(root, name, content):
    """Write regular files only. Never follow a symlink in an extraction path."""
    path = root
    for part in PurePosixPath(name).parts:
        if part in (".", "..") or "/" in part:
            raise ValueError(f"Unexpected archive path {name}")
        path = path / part
        if path.is_symlink():
            raise ValueError(f"Symlink in output path {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        if not path.is_file() or path.read_bytes() != content:
            raise FileExistsError(f"Different data at {path}. Choose a clean destination.")
        return
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as out:
        temp = Path(out.name)
        out.write(content)
    try:
        os.link(temp, path)
    finally:
        temp.unlink()


class ArchiveStream:
    """Consume exactly one complete zstd frame, including its checksum.

    The usual stream_reader can return EOF on truncated input after tar has
    already seen its final member. decompressobj provides an explicit EOF flag.
    """

    def __init__(self, raw):
        self.raw = raw
        self.decoder = zstd.ZstdDecompressor().decompressobj()
        self.data = b""
        self.offset = 0
        self.decoded = 0

    def read(self, size):
        while self.offset == len(self.data):
            if self.decoder.eof:
                if self.decoder.unused_data or self.raw.read(1):
                    raise ValueError("Unexpected data after archive checksum")
                return b""
            chunk = self.raw.read(32768)
            if not chunk:
                raise ValueError("Truncated zstd archive")
            self.data = self.decoder.decompress(chunk)
            self.decoded += len(self.data)
            if self.decoded > MAX_ARCHIVE:
                raise ValueError("Oversized archive")
            self.offset = 0
        start = self.offset
        self.offset = min(start + size, len(self.data))
        return self.data[start : self.offset]


def read_archive(path, bundle, sources=None, target=None):
    """Compare every decompressed byte with local inputs, or install in target."""
    total = 0
    names = set()
    with path.open("rb") as f:
        stream = ArchiveStream(f)
        with tarfile.open(mode="r|", fileobj=stream) as tar:
            for item in tar:
                name = item.name
                total += item.size
                if (
                    not item.isreg()
                    or item.issparse()
                    or item.pax_headers
                    or name in names
                    or not 0 < item.size <= MAX_MEMBER
                    or total > MAX_ARCHIVE
                    or not bundle.allowed(name)
                ):
                    raise ValueError(f"Unsafe archive member {name!r} in {path}")
                names.add(name)
                with tar.extractfile(item) as handle:
                    data = handle.read()
                if len(data) != item.size:
                    raise ValueError(f"Truncated {name}")
                if sources is not None and (name not in sources or data != sources[name].read_bytes()):
                    raise ValueError(f"Content differs from source for {name}")
                if target is not None:
                    put(target, name, data)
        # Force zstd to consume the checksum after tar's zero padding.
        while True:
            padding = stream.read(65536)
            if not padding:
                break
            if padding.strip(b"\x00"):
                raise ValueError(f"Unexpected data following {path}")
    bundle.check_names(names)
    if sources is not None and names != set(sources):
        raise ValueError(f"Archive members differ for {path}")
    return len(names)


def digests(path):
    size = path.stat().st_size
    sha = hashlib.sha256()
    git = hashlib.sha1(f"blob {size}\0".encode())
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            sha.update(chunk)
            git.update(chunk)
    return {"size": size, "sha256": sha.hexdigest(), "git": git.hexdigest()}


def compare_remote(file, expected):
    good = file.lfs.sha256 == expected["sha256"] if file.lfs else file.blob_id == expected["git"]
    if not good or file.size != expected["size"]:
        raise ValueError(f"Hub size or hash mismatch for {file.rfilename}")


def match_bundles(roster, parts, bags):
    if bags and not set(bags).issubset(roster):
        raise ValueError(f"Unknown recordings: {sorted(set(bags) - set(roster))}")
    if "tasks" in parts:
        yield Bundle("tasks")
    for bag in sorted(set(bags or roster)):
        for part in PARTS[1:]:
            if part in parts:
                yield Bundle(part, bag)


def download(args):
    from huggingface_hub import HfApi

    api = HfApi(token=False if args.anonymous else None)
    info = api.repo_info(args.repo, revision=args.revision, repo_type="dataset", files_metadata=True)
    files = {f.rfilename: f for f in info.siblings}
    roster = {
        PurePosixPath(path).name[:-8]
        for path in files
        if path.startswith("recordings/")
        and path.endswith(".tar.zst")
        and BAG.fullmatch(PurePosixPath(path).name[:-8])
    }
    if not roster:
        raise ValueError(f"No STARBench recordings found at {args.repo}@{info.sha}")
    print(f"Installing {args.repo}@{info.sha} to {args.output}")
    parts = args.parts or PARTS
    if args.memory_only:
        parts = [p for p in parts if p != "frames"]
    for bundle in match_bundles(roster, parts, args.bag):
        key = bundle.remote
        local = Path(
            api.hf_hub_download(
                args.repo, key, revision=info.sha, repo_type="dataset", cache_dir=args.cache_dir
            )
        )
        compare_remote(files[key], digests(local))
        count = read_archive(local, bundle, target=args.output)
        if bundle.part == "tasks":
            list(all_tasks(args.output / "starbench_tasks", roster))
        print(f"Installed {key} ({count} files)", flush=True)


def verified_archives(args):
    """Only files selected from the canonical roster can be sent to the Hub."""
    roster = set(recordings(args.source))
    tasks = list(all_tasks(args.tasks, roster))
    if len(roster) != 162 or len(tasks) != 443 or sum(r is not None for _, r, _ in tasks) != 360:
        raise ValueError("Expected 162 recordings, 443 original task files and 360 indexed tasks")
    ready = {p.stem for p in (args.build / "quality" / "complete").glob("scene*.json")} & roster
    bags = getattr(args, "bag", None)
    if getattr(args, "ready", False):
        if not ready:
            raise ValueError("No validated recordings")
        bags = sorted(ready)
    if not set(bags or roster).issubset(ready):
        raise ValueError("Requested recordings have not all passed the memory checks")
    reports = {}
    for bundle in match_bundles(roster, PARTS, bags):
        sources = bundle.sources(args.build, args.tasks, roster)
        dest = args.release / bundle.remote
        if args.command == "pack" and (args.rebuild or not dest.exists()):
            create_archive(dest, sources)
        count = read_archive(dest, bundle, sources=sources)
        reports[bundle.remote] = dict(digests(dest), members=count)
        if bundle.part in ("frames", "tasks"):
            print(f"Checked {bundle.bag or 'task bundle'} ({count} files in {bundle.part})", flush=True)
    total = sum(r["size"] for r in reports.values())
    print(f"Verified {len(reports)} archives, {total} bytes", flush=True)
    if len(reports) == 1 + len(roster) * (len(PARTS) - 1):
        (args.build / "quality" / "archives.json").write_text(json.dumps(reports, indent=2) + "\n")
    return reports


def publish(args, reports):
    from huggingface_hub import CommitOperationAdd, HfApi

    api = HfApi()
    info = api.repo_info(args.repo, repo_type="dataset", files_metadata=True)
    remote = {f.rfilename: f for f in info.siblings}
    additions = []
    for key, report in reports.items():
        if key in remote:
            compare_remote(remote[key], report)
        else:
            additions.append(CommitOperationAdd(path_in_repo=key, path_or_fileobj=args.release / key))
    if additions and args.command == "upload":
        # Staging by batch limits retry cost. Only the final commit exposes the
        # data. Parent pinning prevents silently replacing concurrent changes.
        for i in range(0, len(additions), 20):
            chunk = additions[i : i + 20]
            api.preupload_lfs_files(
                args.repo, additions=chunk, repo_type="dataset", num_threads=args.workers, free_memory=False
            )
            print(f"Staged {i + len(chunk)}/{len(additions)}", flush=True)
        commit = api.create_commit(
            args.repo,
            operations=additions,
            repo_type="dataset",
            commit_message="Add STARBench recordings, memories and tasks",
            parent_commit=info.sha,
            num_threads=args.workers,
        )
        print(commit.commit_url)
        info = api.repo_info(args.repo, repo_type="dataset", files_metadata=True, revision=commit.oid)
        remote = {f.rfilename: f for f in info.siblings}
    for key, report in reports.items():
        compare_remote(remote[key], report)
    print(f"Matched {len(reports)} remote archives at {args.repo}@{info.sha}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    subs = p.add_subparsers(dest="command", required=True)
    down = subs.add_parser("download", help="Install all data or a selection in an output directory")
    down.add_argument("output", type=Path)
    down.add_argument("--repo", default=DEFAULT_REPO)
    down.add_argument("--revision", default="main")
    down.add_argument("--cache-dir", type=Path)
    down.add_argument("--anonymous", action="store_true")
    down.add_argument("--bag", action="append", help="Recording name. Repeat for multiple recordings")
    subset = down.add_mutually_exclusive_group()
    subset.add_argument("--parts", nargs="+", choices=PARTS)
    subset.add_argument("--memory-only", action="store_true", help="Install everything except frames")
    for name in ("pack", "verify", "upload", "verify-remote"):
        cmd = subs.add_parser(name)
        cmd.add_argument(
            "--build", type=Path, required=True, help="Local build with recordings/ and quality/"
        )
        cmd.add_argument("--source", type=Path, required=True, help="Original starbench_data directory")
        cmd.add_argument("--tasks", type=Path, required=True, help="Original starbench_tasks directory")
        cmd.add_argument("--release", type=Path, required=True, help="Local archive directory")
        if name in ("pack", "verify"):
            subset = cmd.add_mutually_exclusive_group()
            subset.add_argument("--bag", action="append")
            subset.add_argument(
                "--ready", action="store_true", help="Only recordings already captioned and checked"
            )
        else:
            cmd.add_argument("--repo", default=DEFAULT_REPO)
        if name == "pack":
            cmd.add_argument("--rebuild", action="store_true", help="Regenerate requested local archives")
        if name == "upload":
            cmd.add_argument("--workers", type=int, default=4)
    args = p.parse_args()
    if args.command == "download":
        return download(args)
    if args.command == "upload":
        from audit_dataset import audit, review_needed

        report = audit(args.source, args.tasks, args.build)
        if review_needed(report):
            raise ValueError("Review dataset differences before publishing")
    reports = verified_archives(args)
    if args.command in ("upload", "verify-remote"):
        publish(args, reports)


if __name__ == "__main__":
    main()
