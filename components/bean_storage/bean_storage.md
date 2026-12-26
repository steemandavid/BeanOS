# Bean Storage component

The external flash of 2 MB: a FAT file system with wear levelling, mounted at `/extflash`.

| File | Content |
|---|---|
| `bean_storage.c` | Mounting, list of files, settings file, free space |
| `storage_safe.c`, `safe_sector.c` | A copy of each change to the file list goes to the `journal` partition first, so a power loss cannot damage it |
| `include/storage_log.h` | A log file with reserved space, that is written in flight without touching the file list |
| `bean_storage_usb.c` | The same memory as a USB stick |

- The file system and the USB stick are never active together. Leaving stick mode is a restart.
- Only a blank chip is formatted, never a damaged one.
- Writing goes at about 27 kB/s with pauses up to 0.3 s. That is why only the recorder task writes, behind a buffer of 64 kB.

The layout is in [Architecture](../../docs/ARCHITECTURE.md#memory-layout).
