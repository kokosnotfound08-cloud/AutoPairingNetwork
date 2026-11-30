#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "AutoPairingConfig.h"

namespace apn {

namespace detail {
template <typename T>
struct IsPointer {
    static const bool value = false;
};

template <typename T>
struct IsPointer<T*> {
    static const bool value = true;
};

template <typename T>
struct IsPointer<const T*> {
    static const bool value = true;
};

template <typename T>
struct RemoveReference {
    typedef T type;
};

template <typename T>
struct RemoveReference<T&> {
    typedef T type;
};

template <typename T>
struct RemoveReference<T&&> {
    typedef T type;
};

template <typename T, typename U>
struct IsSame {
    static const bool value = false;
};

template <typename T>
struct IsSame<T, T> {
    static const bool value = true;
};
}  // namespace detail

/**
 * Zero-allocation, C++11-compatible inline callback wrapper supporting
 * plain function pointers, stateless lambdas, and small capturing lambdas
 * (up to 2 * sizeof(void*) captured state, e.g. [this] or [&ctx]).
 */
template <typename Signature>
class Callback;

template <typename Ret, typename... Args>
class Callback<Ret(Args...)> {
public:
    Callback() : invoke_(nullptr), copy_(nullptr) {
        memset(storage_, 0, sizeof(storage_));
    }

    Callback(const Callback& other) : invoke_(other.invoke_), copy_(other.copy_) {
        memset(storage_, 0, sizeof(storage_));
        if (copy_) {
            copy_(storage_, other.storage_);
        }
    }

    Callback& operator=(const Callback& other) {
        if (this == &other) {
            return *this;
        }
        invoke_ = other.invoke_;
        copy_ = other.copy_;
        memset(storage_, 0, sizeof(storage_));
        if (copy_) {
            copy_(storage_, other.storage_);
        }
        return *this;
    }

    Callback(Ret (*fn)(Args...)) : invoke_(nullptr), copy_(nullptr) {
        memset(storage_, 0, sizeof(storage_));
        if (fn) {
            typedef Ret (*FnPtr)(Args...);
            memcpy(storage_, &fn, sizeof(FnPtr));
            invoke_ = &invokeFnPtr<FnPtr>;
            copy_ = &copyPod<FnPtr>;
        }
    }

    template <typename Functor>
    Callback(const Functor& f) : invoke_(nullptr), copy_(nullptr) {
        static_assert(sizeof(Functor) <= sizeof(storage_),
                      "Callback functor exceeds inline storage (max 4 pointers)");
        memset(storage_, 0, sizeof(storage_));
        memcpy(storage_, &f, sizeof(Functor));
        invoke_ = &invokeFunctor<Functor>;
        copy_ = &copyPod<Functor>;
    }

    Callback& operator=(Ret (*fn)(Args...)) {
        *this = Callback(fn);
        return *this;
    }

    template <typename Functor>
    Callback& operator=(const Functor& f) {
        *this = Callback(f);
        return *this;
    }

    void reset() {
        invoke_ = nullptr;
        copy_ = nullptr;
        memset(storage_, 0, sizeof(storage_));
    }

    explicit operator bool() const {
        return invoke_ != nullptr;
    }

    Ret operator()(Args... args) const {
        return invoke_(storage_, args...);
    }

private:
    typedef Ret (*InvokeFn)(const uint8_t*, Args...);
    typedef void (*CopyFn)(uint8_t*, const uint8_t*);

    template <typename FnPtr>
    static Ret invokeFnPtr(const uint8_t* buf, Args... args) {
        FnPtr fn = nullptr;
        memcpy(&fn, buf, sizeof(FnPtr));
        return fn(args...);
    }

    template <typename Functor>
    static Ret invokeFunctor(const uint8_t* buf, Args... args) {
        alignas(void*) uint8_t aligned[sizeof(storage_)];
        memcpy(aligned, buf, sizeof(Functor));
        const Functor* f = reinterpret_cast<const Functor*>(aligned);
        return (*f)(args...);
    }

    template <typename T>
    static void copyPod(uint8_t* dst, const uint8_t* src) {
        memcpy(dst, src, sizeof(T));
    }

    alignas(void*) uint8_t storage_[4 * sizeof(void*)];
    InvokeFn invoke_;
    CopyFn copy_;
};

struct PacketInfo {
    uint16_t srcId;
    uint16_t dstId;
    uint16_t seq;
    uint8_t srcMac[6];
    int8_t rssi;
    bool isBroadcast;
    bool wasQueued;
    bool isSleepyNode;
    char srcName[APN_MAX_NODE_NAME_LEN];

    PacketInfo()
        : srcId(0),
          dstId(0),
          seq(0),
          rssi(0),
          isBroadcast(false),
          wasQueued(false),
          isSleepyNode(false) {
        memset(srcMac, 0, sizeof(srcMac));
        memset(srcName, 0, sizeof(srcName));
    }
};

struct NodeInfo {
    bool inUse;
    uint16_t nodeId;
    uint8_t mac[6];
    char name[APN_MAX_NODE_NAME_LEN];
    bool sleepy;
    uint8_t capabilities;
    int8_t lastRssi;
    uint32_t wakeIntervalMs;
    uint32_t lastSeenMs;
    uint16_t lastDataSeq;
    bool hasLastDataSeq;
    uint16_t lastCmdSeq;
    bool hasLastCmdSeq;
    uint32_t haDiscoveredMask;

    NodeInfo()
        : inUse(false),
          nodeId(0),
          sleepy(false),
          capabilities(0),
          lastRssi(0),
          wakeIntervalMs(0),
          lastSeenMs(0),
          lastDataSeq(0),
          hasLastDataSeq(false),
          lastCmdSeq(0),
          hasLastCmdSeq(false),
          haDiscoveredMask(0) {
        memset(mac, 0, sizeof(mac));
        memset(name, 0, sizeof(name));
    }
};

struct UplinkPacket {
    uint16_t nodeId;
    uint16_t seq;
    int8_t rssi;
    bool isSleepy;
    uint8_t payloadLen;
    uint32_t receivedMs;
    uint8_t srcMac[6];
    char nodeName[APN_MAX_NODE_NAME_LEN];
    uint8_t payload[APN_UPLINK_PAYLOAD_MAX];

    UplinkPacket()
        : nodeId(0),
          seq(0),
          rssi(0),
          isSleepy(false),
          payloadLen(0),
          receivedMs(0) {
        memset(srcMac, 0, sizeof(srcMac));
        memset(nodeName, 0, sizeof(nodeName));
        memset(payload, 0, sizeof(payload));
    }
};

struct MailboxEntry {
    bool inUse;
    uint16_t targetNodeId;
    uint16_t srcNodeId;
    uint8_t commandId;
    uint8_t payloadLen;
    uint8_t payload[APN_MAX_CMD_QUEUE_PAYLOAD];
    uint32_t createdMs;

    MailboxEntry()
        : inUse(false),
          targetNodeId(0),
          srcNodeId(0),
          commandId(0),
          payloadLen(0),
          createdMs(0) {
        memset(payload, 0, sizeof(payload));
    }
};

struct Stats {
    uint32_t txPackets;
    uint32_t rxPackets;
    uint32_t txRetries;
    uint32_t txFailures;
    uint32_t rxDroppedCrc;
    uint32_t rxDroppedDup;
    uint32_t pairAttempts;
    uint32_t pairSuccesses;
    uint32_t mailboxQueued;
    uint32_t mailboxDelivered;
    uint32_t uplinkQueued;
    uint32_t uplinkDropped;

    Stats()
        : txPackets(0),
          rxPackets(0),
          txRetries(0),
          txFailures(0),
          rxDroppedCrc(0),
          rxDroppedDup(0),
          pairAttempts(0),
          pairSuccesses(0),
          mailboxQueued(0),
          mailboxDelivered(0),
          uplinkQueued(0),
          uplinkDropped(0) {}
};

template <typename T>
inline bool unpack(const uint8_t* data, size_t len, T& out) {
    static_assert(!detail::IsPointer<T>::value, "Cannot unpack into pointer type");
    if (!data || len < sizeof(T)) {
        return false;
    }
    memcpy(&out, data, sizeof(T));
    return true;
}

typedef Callback<void(const PacketInfo& info, const uint8_t* data, size_t len)> DataCallback;
typedef Callback<void(const PacketInfo& info, uint8_t commandId, const uint8_t* payload, size_t len)> CommandCallback;
typedef Callback<void(const NodeInfo& node)> NodeEventCallback;
typedef Callback<void(uint16_t nodeId, const uint8_t mac[6], uint8_t channel)> PairedCallback;

}  // namespace apn
