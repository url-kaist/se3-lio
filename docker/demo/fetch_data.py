#!/usr/bin/env python3
"""Fetch complete NTU VIRAL sequences, keeping only the topics SE(3)-LIO reads.

Source: the public copy published by the dataset authors (no account needed),
https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET (CC BY-NC-SA 4.0).
Each sequence is a deflated zip with a 8-23 GB rosbag, mostly camera images, so the
zip is downloaded whole (resumable), its SHA-256 is checked, and every message of the
LiDAR and IMU topics is copied unchanged into a smaller bag. The zip is then deleted.
Only the Python standard library is needed.

usage: python3 fetch_data.py <data_dir> [sequence ...]    (default: sbs_01 spms_01, 9.6 GB)
"""
import hashlib
import pathlib
import struct
import sys
import time
import urllib.error
import urllib.request
import zipfile

ROOT = "https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/resolve/main"
TOPICS = ("/os1_cloud_node1/points", "/imu/imu")
MAGIC = b"#ROSBAG V2.0\n"
SHA256 = {
    "eee_01": "7cd8e99bd0ed250638dd98a7157d0ebe334bacd4d3d544f2385540dfb1ad4279",
    "sbs_01": "16063577be7b0d8b6ca89e40cf3ec45d603469048e7d989d25bab88f3950c390",
    "rtp_01": "3762406f683acbaa61f0862790167f1fbf385ea76481c1cc30734aabfc068b60",
    "tnp_01": "27e3f37f600ddfbf7efc67573f20cf82cb8c22d8e70f87a0580f4c1dee4fd653",
    "spms_01": "3a49cbe1bffdb0a18d0b16459545c5b4b24a46674a9da2c071fa14a5044779ca",
}


def download(url, path):
    """Resumable download of url to path."""
    part = path.with_name(path.name + ".part")
    for attempt in range(60):
        have = part.stat().st_size if part.exists() else 0
        request = urllib.request.Request(url, headers={"Range": f"bytes={have}-"})
        try:
            with urllib.request.urlopen(request, timeout=60) as res:  # nosec B310 (fixed https URL)
                total = int(res.headers["Content-Range"].split("/")[1])
                with open(part, "ab") as out:
                    while True:
                        block = res.read(1 << 20)
                        if not block:
                            break
                        out.write(block)
            if part.stat().st_size == total:
                part.rename(path)
                return
        except urllib.error.HTTPError as err:
            if err.code == 416:
                part.rename(path)
                return
            print(f"[fetch] HTTP {err.code}, retrying", flush=True)
        except OSError as err:
            print(f"[fetch] {err}, retrying", flush=True)
        time.sleep(min(5 * (attempt + 1), 60))
    raise SystemExit("[fetch] the server kept failing; run the script again to resume")


def digest(path):
    """SHA-256 of a file."""
    sha = hashlib.sha256()
    with open(path, "rb") as src:
        for block in iter(lambda: src.read(1 << 22), b""):
            sha.update(block)
    return sha.hexdigest()


def fields(header):
    """Parse the header fields of a bag record."""
    out, i = {}, 0
    while i < len(header):
        size = struct.unpack_from("<I", header, i)[0]
        key, value = header[i + 4:i + 4 + size].split(b"=", 1)
        out[key.decode()] = value
        i += 4 + size
    return out


def record(buf, i):
    """Read the record at offset i of buf; return header fields, data and the next offset."""
    size = struct.unpack_from("<I", buf, i)[0]
    head = fields(buf[i + 4:i + 4 + size])
    i += 4 + size
    size = struct.unpack_from("<I", buf, i)[0]
    return head, buf[i + 4:i + 4 + size], i + 4 + size


def exactly(src, size):
    """Read exactly size bytes, or b'' at the end of the stream."""
    data = src.read(size)
    if data and len(data) != size:
        raise SystemExit("[fetch] truncated bag")
    return data


def stream_records(src):
    """Yield (header fields, data) of the top-level records of a bag stream."""
    if src.read(len(MAGIC)) != MAGIC:
        raise SystemExit("[fetch] not a rosbag 2.0 file")
    while True:
        size = src.read(4)
        if not size:
            return
        head = fields(exactly(src, struct.unpack("<I", size)[0]))
        yield head, exactly(src, struct.unpack("<I", exactly(src, 4))[0])


def make_record(data, **items):
    """Serialise one bag record."""
    head = b""
    for key, value in items.items():
        field = key.encode() + b"=" + value
        head += struct.pack("<I", len(field)) + field
    return struct.pack("<I", len(head)) + head + struct.pack("<I", len(data)) + data


def u32(value):
    """Little-endian uint32."""
    return struct.pack("<I", value)


class BagWriter:
    """Minimal writer of an uncompressed, indexed ROS 1 bag."""

    def __init__(self, path):
        self.out = open(path, "wb")
        self.conns, self.infos = {}, []
        self.chunk, self.index = bytearray(), {}
        self.out.write(MAGIC + self.head(0))

    def head(self, index_pos):
        """Bag header record, padded to 4096 bytes."""
        data = make_record(b"", op=b"\x03", index_pos=struct.pack("<Q", index_pos),
                           conn_count=u32(len(self.conns)), chunk_count=u32(len(self.infos)))
        pad = 4096 - len(data)
        return data[:-4] + u32(pad) + b" " * pad

    def connection(self, conn, raw):
        """Add a connection record once."""
        if conn not in self.conns:
            self.conns[conn] = raw
            self.chunk += raw

    def message(self, conn, stamp, raw):
        """Add one message record."""
        self.index.setdefault(conn, []).append((struct.unpack("<II", stamp), len(self.chunk)))
        self.chunk += raw
        if len(self.chunk) > 768 * 1024:
            self.flush()

    def flush(self):
        """Write the current chunk and its index records."""
        if not self.index:
            return
        times = [t for entries in self.index.values() for t, _ in entries]
        self.infos.append((self.out.tell(), min(times), max(times),
                           {c: len(e) for c, e in self.index.items()}))
        self.out.write(make_record(bytes(self.chunk), op=b"\x05", compression=b"none",
                                   size=u32(len(self.chunk))))
        for conn, entries in self.index.items():
            body = b"".join(struct.pack("<II", *t) + u32(off) for t, off in entries)
            self.out.write(make_record(body, op=b"\x04", ver=u32(1), conn=u32(conn),
                                       count=u32(len(entries))))
        self.chunk, self.index = bytearray(), {}

    def close(self):
        """Write the bag index and the final header."""
        self.flush()
        index_pos = self.out.tell()
        for raw in self.conns.values():
            self.out.write(raw)
        for pos, first, last, counts in self.infos:
            body = b"".join(struct.pack("<II", c, n) for c, n in counts.items())
            self.out.write(make_record(body, op=b"\x06", ver=u32(1),
                                       chunk_pos=struct.pack("<Q", pos),
                                       start_time=struct.pack("<II", *first),
                                       end_time=struct.pack("<II", *last),
                                       count=u32(len(counts))))
        self.out.seek(len(MAGIC))
        self.out.write(self.head(index_pos))
        self.out.close()


def filter_bag(src, path):
    """Copy the wanted topics of the bag stream src; return (copied, indexed) counts."""
    writer, wanted, copied, indexed = BagWriter(path), {}, {}, {}
    for head, data in stream_records(src):
        if head["op"] == b"\x06":      # chunk info: the original's own message counts
            for conn, count in struct.iter_unpack("<II", data):
                indexed[conn] = indexed.get(conn, 0) + count
        if head["op"] != b"\x05":
            continue
        if head["compression"] != b"none":
            raise SystemExit("[fetch] compressed chunks are not supported")
        i = 0
        while i < len(data):
            start = i
            items, _, i = record(data, i)
            conn = struct.unpack("<I", items["conn"])[0]
            if items["op"] == b"\x07" and items["topic"].decode() in TOPICS:
                wanted[conn] = items["topic"].decode()
                writer.connection(conn, data[start:i])
            elif items["op"] == b"\x02" and conn in wanted:
                writer.message(conn, items["time"], data[start:i])
                copied[conn] = copied.get(conn, 0) + 1
    writer.close()
    return ({wanted[c]: n for c, n in copied.items()},
            {wanted[c]: indexed.get(c, 0) for c in wanted})


def fetch(name, data):
    """Fetch the ground truth and the filtered bag of one sequence."""
    truth, bag = data / f"{name}_leica.csv", data / f"{name}.bag"
    if not truth.exists():
        download(f"{ROOT}/ground_truth/{name}/ground_truth.csv", truth)
    if bag.exists():
        print(f"[fetch] {bag} is already there", flush=True)
        return
    archive = data / f"{name}.zip"
    if not archive.exists():
        download(f"{ROOT}/sequences/{name}.zip", archive)
    if name in SHA256 and digest(archive) != SHA256[name]:
        raise SystemExit(f"[fetch] {archive}: wrong SHA-256; delete it and run again")
    temp = bag.with_suffix(".tmp")
    with zipfile.ZipFile(archive) as pack, pack.open(f"{name}/{name}.bag") as src:
        copied, indexed = filter_bag(src, temp)
    if copied != indexed or set(copied) != set(TOPICS):
        raise SystemExit(f"[fetch] incomplete: {copied} instead of {indexed}")
    temp.rename(bag)
    archive.unlink()
    print(f"[fetch] {bag}: {copied} (all messages of the original bag)", flush=True)


def main():
    """Fetch the sequences named on the command line."""
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    data = pathlib.Path(sys.argv[1])
    data.mkdir(parents=True, exist_ok=True)
    for name in sys.argv[2:] or ["sbs_01", "spms_01"]:
        fetch(name, data)


if __name__ == "__main__":
    main()
