#pragma once

// Initialize the queues before starting Storage, including in HIL.
void initializeStorage();
void serviceStorage();
void wakeStorage();
#if !COFLY_BUILD_HIL
void serviceStorageFiles();
#endif
// A verified operation waits on its own completion. Only Storage runs
// callbacks, including boot and nested operations.
using StorageOperation = bool (*)(void *);
bool runStorageOperation(StorageOperation operation, void *context);
