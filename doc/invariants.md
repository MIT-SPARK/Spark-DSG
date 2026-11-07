Things to keep track of:

- `is_active` is a poor design choice and Hydra should track `is_active` outside of the scene graph
- merge ideally wouldn't have to track removed nodes and edges directly, should be possible if invariants considered correctly
- removed nodes in frontend should be partitioned from added nodes in the backend
