# Only the registered provider for this node ID should reply.
string node_id
# Echo this gateway correlation ID in RpcResponse. The client supplies the separate id field.
string call_id
string id
string method
# JSON-encoded parameters for the registered method.
string params
