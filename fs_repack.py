import os
import struct
from littlefs import LittleFS
from littlefs.context import UserContext

# Must match fs_recovery.py / the on-device _boot.py exactly.
START_OFFSET = 0x180000      # 1.5 MiB - filesystem base (empirically confirmed)
BLOCK_SIZE = 4096
READ_SIZE = 32
PROG_SIZE = 256
LOOKAHEAD_SIZE = 32
TOTAL_FLASH = 16 * 1024 * 1024
FS_SIZE = TOTAL_FLASH - START_OFFSET
BLOCK_COUNT = FS_SIZE // BLOCK_SIZE

SOURCE_DIR = 'recovered_filesystem'
ORIGINAL_BIN = 'backup_everything.bin'
ORIGINAL_UF2 = 'backup_everything.uf2'
OUT_BIN = 'reader_filesystem_update.bin'
OUT_UF2 = 'reader_filesystem_update.uf2'

# --- Build a fresh littlefs image from SOURCE_DIR ---
context = UserContext(buffsize=FS_SIZE)  # starts as all-0xFF, like erased flash
fs = LittleFS(
    context=context,
    block_size=BLOCK_SIZE,
    block_count=BLOCK_COUNT,
    read_size=READ_SIZE,
    prog_size=PROG_SIZE,
    lookahead_size=LOOKAHEAD_SIZE,
    name_max=255,
    file_max=2147483647,
    attr_max=1022,
    mount=False,
)
fs.format()
fs.mount()

print(f'Packing "{SOURCE_DIR}/" into a {FS_SIZE} byte littlefs image...')
for root, dirs, files in os.walk(SOURCE_DIR):
    rel_root = os.path.relpath(root, SOURCE_DIR)
    for d in dirs:
        v_dir = d if rel_root == '.' else f'{rel_root}/{d}'
        fs.makedirs('/' + v_dir, exist_ok=True)
    for name in files:
        local_path = os.path.join(root, name)
        v_path = name if rel_root == '.' else f'{rel_root}/{name}'
        with open(local_path, 'rb') as f:
            data = f.read()
        with fs.open('/' + v_path, 'wb') as fh:
            fh.write(data)
        print(f' -> Packed /{v_path} ({len(data)} bytes)')

fs.unmount()
fs_image = bytes(context.buffer)

# --- Splice: keep the original firmware region, swap in the new filesystem ---
with open(ORIGINAL_BIN, 'rb') as f:
    firmware_region = f.read(START_OFFSET)

new_image = firmware_region + fs_image
assert len(new_image) == TOTAL_FLASH
with open(OUT_BIN, 'wb') as f:
    f.write(new_image)
print(f'\nWrote {OUT_BIN} ({len(new_image)} bytes)')

# --- Re-wrap as UF2, copying the original file's magic/flags/family ---
with open(ORIGINAL_UF2, 'rb') as f:
    header0 = f.read(32)
_, _, flags, base_addr, payload_size, _, _, family = struct.unpack('<8I', header0)
UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30

num_blocks = len(new_image) // payload_size
with open(OUT_UF2, 'wb') as out:
    for block_no in range(num_blocks):
        offset = block_no * payload_size
        payload = new_image[offset:offset + payload_size]
        header = struct.pack(
            '<8I', UF2_MAGIC_START0, UF2_MAGIC_START1, flags,
            base_addr + offset, payload_size, block_no, num_blocks, family,
        )
        block = header + payload + b'\x00' * (476 - payload_size) + struct.pack('<I', UF2_MAGIC_END)
        out.write(block)

print(f'Wrote {OUT_UF2} ({num_blocks} blocks) - copy this onto the RPI-RP2 drive in BOOTSEL mode.')
