# Offline SUSTechPOINTS review deployment

Upstream: <https://github.com/naurril/SUSTechPOINTS>, commit
`50fa18871a6d46507ff9057175669235885f79f9`, GPL-3.0. The complete upstream
`LICENSE` remains in the unmodified checkout under
`data/annotation3d/tools/SUSTechPOINTS/LICENSE` and is served at `/LICENSE`.

This deployment serves the original front end with a separate server and a small
review toolbar. The served HTML adds CPU-only initialization, same-origin request
tokens, local help, and the toolbar. No changes are written into upstream files.
The original server, shell/crop endpoints and Python ML modules are not executed.
The accompanying deployment/server/toolbar source is included in this repository.
