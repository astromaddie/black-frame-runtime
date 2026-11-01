# BLACK Frame native runtime

Initial source is the tracked `xboxrecomp/` tree from
`https://github.com/antoxa2584x/flatout2-sw`, local Frame branch commit
`94a86f0a1b2469fe431fa4740542f1be8fc4990d`.

The native Vulkan renderer, portable generated-code helpers, MMIO rewriting,
and existing OpenXR implementation come from that tree. Original licensing
and attribution files are retained. No retail game files, generated game
function bodies, saves or binaries are included.

BLACK's original Windows runtime remains pinned separately in the parent
project at `third_party/xboxrecomp`. Changes here must preserve provenance
when importing specific fixes from it or other XboxRecomp forks.
