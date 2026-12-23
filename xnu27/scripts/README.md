Copies of scripts/ or kits/PongPlatform24/build-support/merged-scripts/ files that must differ for xnu-12377, and what
those copies import.
build.py puts them over the overlay last. The originals are shared with the 18.7 build and are not edited.
A change to an original has to be carried over here by hand; `xnu27` comments mark what differs.

Two shared scripts are edited in the overlay instead of being copied: `build.py` changes one line of `patch_armcpu_t970.py`
(`idle_tick_in_timebase`) and one of `build-t970-ath11k-link.py` (`wifi_27`), and stops if that line is no longer there.

| copy | of | difference |
|---|---|---|
| `build-pong-ufs-ipados18-macos.py` | merged-scripts | two warnings off that the 12377 headers raise under `-Werror`; runs `ufs_extents_27.py` after the shared NativeUfs patch |
| `ufs_extents_27.py` | new | a damaged or missing SHNGEXT1 extent table is refused, and no disk is published, where the shared patch goes on as if the image were contiguous. Checked by `../test_ufs_extents.py` |
| `t970_wifi_27_edits.py` | new | the 27 sizes of three Wi-Fi requests, as edits of `PongWifiNet.cpp` after the shared ones. Checked by `../test_wifi_abi.py` |
