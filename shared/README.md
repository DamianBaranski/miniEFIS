# Shared code

Code used by more than one unit on the MiniEFIS CAN bus. It is plain,
portable C++17: no ESP-IDF, no CMSIS, no allocation, so the display unit,
the RSU firmware and the host tests all build the same files.

| File | What | Built by |
| --- | --- | --- |
| `include/miniefis/protocol.h` | Node numbers, CAN identifiers, frame packing, bootloader commands | DU, RSU |
| `include/miniefis/image.h`, `src/image.cpp` | The application image header at `0x100` and its check | DU, RSU |
| `include/miniefis/crc32.h`, `src/crc32.cpp` | zlib CRC-32 | DU, RSU |
| `include/miniefis/boot_engine.h`, `src/boot_engine.cpp` | The bootloader's command handling, flash behind an interface | RSU bootloader (and the EIU's, later) |
| `include/miniefis/node_updater.h`, `src/node_updater.cpp` | The host side of a node update: Enter, Erase, Write, Verify, Run | DU |

Include them as `#include "miniefis/protocol.h"`.

* The display unit compiles them as the ESP-IDF component
  `miniEFIS/components/miniefis_shared`.
* The RSU adds `include/` and the sources it needs in its
  `CMakeLists.txt` (`SHARED_DIR`).

The bus itself is described in `../miniEFIS/docs/CAN_PROTOCOL.md`, the
bootloader in `../miniEFIS_rsu/docs/BOOTLOADER.md`. A change to
`protocol.h` changes every unit at once: rebuild and update them together.

## Tests

```sh
cmake -S test -B build-host && cmake --build build-host && ctest --test-dir build-host
```

`test/test_node_updater.cpp` runs the node updater against the real
bootloader command engine, over a simulated bus and STM32F103 flash:
an update from a running application, the airborne refusal, a bad image
refused before anything is sent, a silent application caught at power-up,
nobody answering, a lost data frame and the block sent again, a flash
error, the wrong device, an image too large, another node. The RSU's own
tests (`../miniEFIS_rsu/test`) cover the protocol packing, the image
check and the command engine in detail.
