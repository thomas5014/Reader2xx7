import os
try:
    from littlefs import LittleFS
    from littlefs.context import UserContext
except ImportError:
    print('Installing littlefs-python...'); os.system('pip install littlefs-python')
    from littlefs import LittleFS
    from littlefs.context import UserContext

# --- Real on-flash layout, found empirically by scanning the dump for the ---
# --- littlefs superblock magic ("littlefs") rather than assuming a value. ---
# Two copies were found at file offsets 1572872 and 1576968 (8 bytes into
# their blocks, after the 4-byte revision count + 4-byte tag header), i.e.
# block-aligned at 1572864 = 0x180000 = 1.5 MiB, 4096 bytes apart. That's
# BLOCK_SIZE=4096 and FS start = 0x180000, not the 1 MiB previously assumed.
START_OFFSET = 0x180000      # 1.5 MiB - real MicroPython filesystem base
BLOCK_SIZE = 4096            # FLASH_SECTOR_SIZE
READ_SIZE = 32               # VfsLfs2 default (see extmod/vfs_lfs.c)
PROG_SIZE = 256               # rp2 port's _boot.py mounts with progsize=256
LOOKAHEAD_SIZE = 32          # VfsLfs2 default
TOTAL_FLASH = 16 * 1024 * 1024
FS_SIZE = TOTAL_FLASH - START_OFFSET
BLOCK_COUNT = FS_SIZE // BLOCK_SIZE

print(f'Reading backup image... START_OFFSET=0x{START_OFFSET:x} BLOCK_COUNT={BLOCK_COUNT}')
with open('backup_everything.bin', 'rb') as f:
    f.seek(START_OFFSET)
    fs_data = f.read(FS_SIZE)

# littlefs-python expects a UserContext with read/prog/erase/sync callbacks
# bound through cfg's actual slots -- monkeypatching fs.cfg.read/write directly
# doesn't wire them into the C layer and silently no-ops (0 read calls before
# a bogus CORRUPT). Passing context= is the documented way to back it with an
# existing image.
context = UserContext(buffer=bytearray(fs_data))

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

try:
    print('Attempting mount at corrected 1.5 MiB offset...')
    fs.mount()
    print('SUCCESS! Filesystem mounted cleanly.')

    output_dir = 'recovered_filesystem'
    os.makedirs(output_dir, exist_ok=True)

    def extract_tree(path):
        for entry in fs.scandir(path):
            if entry.name in ('.', '..'):
                continue
            v_path = f'{path}/{entry.name}'.lstrip('/')
            local_path = os.path.join(output_dir, v_path)

            if entry.type == 1:  # file
                with fs.open(v_path, 'rb') as fh:
                    content = fh.read()
                os.makedirs(os.path.dirname(local_path) or '.', exist_ok=True)
                with open(local_path, 'wb') as out_f:
                    out_f.write(content)
                print(f' -> Extracted File: /{v_path} ({len(content)} bytes)')
            elif entry.type == 2:  # directory
                os.makedirs(local_path, exist_ok=True)
                extract_tree(v_path)

    extract_tree('/')
    print(f'\nDone! Every file inside your flash partition has been dumped into "{output_dir}/"')

except Exception as e:
    import traceback
    print(f'\nMount failed. Reason: {e}')
    traceback.print_exc()
