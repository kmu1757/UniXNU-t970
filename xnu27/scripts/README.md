Copies of scripts/ or kits/PongPlatform24/build-support/merged-scripts/ files that must differ for xnu-12377.
build.py puts them over the overlay last. The originals are shared with the 18.7 build and are not edited.
A change to an original has to be carried over here by hand; `xnu27` comments mark what differs.

| copy | of | difference |
|---|---|---|
| `build-pong-ufs-ipados18-macos.py` | merged-scripts | two warnings off that the 12377 headers raise under `-Werror` |
