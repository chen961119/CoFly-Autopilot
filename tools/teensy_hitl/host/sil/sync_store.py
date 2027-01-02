"""PC equivalent of the two SD checklist slots. The DLL owns all sync decisions."""
import ctypes as ct
import mmap
import os
from pathlib import Path
import struct
import tempfile
import zlib

# cofly_live.h reserves a staging block for the SIL server. Simulink publishes
# the result only after the matching response, under its normal snapshot lock.
STAGE, ROW, STRIDE = 2048, 80, 304
ACTIVE, SAVE = 128, 1 << 25


def load_slots(folder):
    latest = None
    for slot in (0, 1):
        try:
            data = (folder / f"psync{slot}.bin").read_bytes()
        except FileNotFoundError:
            continue
        if not (12 <= len(data) <= 140 and len(data) % 4 == 0 and data[:4] == b"PSL1"):
            continue
        generation = struct.unpack_from("<I", data, 4)[0]
        if generation % 2 != slot or zlib.crc32(data[:-4]) != struct.unpack_from("<I", data, len(data)-4)[0]:
            continue
        if latest is None or 0 < (generation - latest[0]) % (1 << 32) < 1 << 31:
            latest = generation, data[8:-4]
    return latest or (0, None)


def save_slot(folder, generation, keys):
    body = struct.pack("<4sI", b"PSL1", generation) + keys
    tmp = tempfile.NamedTemporaryFile(dir=folder, delete=False)
    path = Path(tmp.name)
    try:
        with tmp:
            tmp.write(body + struct.pack("<I", zlib.crc32(body)))
        os.replace(path, folder / f"psync{generation % 2}.bin")
    finally:
        path.unlink(missing_ok=True)


class SyncStore:
    def __init__(self, lib, profiles, board, stack, nodes):
        self.nodes = nodes
        lib.sil_parameter_revision.argtypes = ()
        lib.sil_parameter_revision.restype = ct.c_uint32
        self.lib, self.board, self.stack = lib, board, stack
        self.folder = profiles / chr(64 + board)
        self.view = self.last_step = None
        lib.sil_sync_load.argtypes = (ct.c_void_p, ct.c_uint)
        lib.sil_sync_state.argtypes = (ct.c_void_p, ct.c_void_p, ct.c_void_p)

    def publish(self, reply, tuned):
        sid, step = struct.unpack_from("<II", reply, 9)
        flags = struct.unpack_from("<I", reply, 45 if tuned else 41)[0]
        if not tuned:
            if self.view is not None or not flags & ACTIVE:
                return
            # open_live has already created the section before the first chunk.
            self.view = self.stack.enter_context(mmap.mmap(-1, 4096, tagname=r"Local\CoFlyLiveV1_sil"))
            if struct.unpack_from("<I", self.view, STAGE)[0] != sid:
                raise RuntimeError("SIL session mismatch. Rebuild cofly_rt_lockstep_sfun.")
            self.generation, data = load_slots(self.folder)
            # A valid zero-key file must pass a non-null pointer.
            keys = None if data is None else ct.create_string_buffer(data)
            if not self.lib.sil_sync_load(keys, len(data or b"") // 4):
                raise ValueError("Invalid SIL sync registry")
        elif reply[17:19] != bytes(2) or self.last_step == step:
            return  # Failed TUNE or replay of the cached reply.
        row, record, keys = ct.create_string_buffer(STRIDE), ct.create_string_buffer(64), (ct.c_uint32 * 32)()
        count = self.lib.sil_sync_state(row, record, keys)
        data = bytes(keys)[:count*4]
        if not tuned:
            self.saved = data
        else:
            self.last_step = step
            failed = 0
            if flags & SAVE and self.saved != data:
                generation = (self.generation + 1) & 0xffffffff
                try:
                    save_slot(self.folder, generation, data)
                    self.generation, self.saved = generation, data
                except OSError:
                    failed = 1
            struct.pack_into("<III64s", self.view, STAGE+4, step, self.board, failed, record.raw)
        offset = STAGE + ROW + (self.board-1)*STRIDE
        self.view[offset:offset+STRIDE] = row.raw
        # Each DLL owns its revision, including changes received through CAN.
        for board, node in self.nodes.items():
            pos = STAGE + ROW + (board-1)*STRIDE + 276
            struct.pack_into("<I", self.view, pos, node.lib.sil_parameter_revision())
