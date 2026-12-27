#ifndef __CPU_MINOR_ROCKET_TSI_HH__
#define __CPU_MINOR_ROCKET_TSI_HH__

#include "dev/dma_device.hh"
#include "mem/cache/cache.hh"
#include "mem/cache/replacement_policies/random_rp.hh"
#include "mem/coherent_xbar.hh"

namespace gem5
{

struct RocketL2CacheParams;
struct RocketProbeDomainParams;
struct RocketTsiCacheParams;
struct RocketTsiRPParams;

namespace minor
{

class RocketDCache;

class RocketProbeDomain : public CoherentXBar
{
    const std::vector<RocketDCache *> caches;

  protected:
    bool recvTimingReq(PacketPtr pkt, PortID port) override;

  public:
    explicit RocketProbeDomain(const RocketProbeDomainParams &p);
    void restart() { snoopFilter->clear(); }
};

class RocketTsiRP : public replacement_policy::Random
{
    const bool instruction;
    mutable uint16_t state = 1;
    void advance() const;

  public:
    explicit RocketTsiRP(const RocketTsiRPParams &p);
    void restart() { state = 1; }
    void serialize(CheckpointOut &cp) const override;
    void unserialize(CheckpointIn &cp) override;
    void touch(const std::shared_ptr<replacement_policy::ReplacementData>
               &data) const override;
    ReplaceableEntry *getVictim(
        const ReplacementCandidates &candidates) const override;
};

class RocketL2Cache : public Cache
{
    const bool cleanCopies;

  protected:
    void handleTimingReqMiss(PacketPtr pkt, CacheBlk *blk,
                             Tick forward_time, Tick request_time) override;
    void serviceMSHRTargets(MSHR *mshr, PacketPtr pkt, CacheBlk *blk) override;
    void satisfyRequest(PacketPtr pkt, CacheBlk *blk,
                        bool deferred_response, bool pending_downgrade) override;

  public:
    explicit RocketL2Cache(const RocketL2CacheParams &p);
    /** Read a line in zero time if it is missing, only while drained.
     *  @return whether the line was already present */
    bool hold(Addr line);
};

class RocketTsiCache : public RocketL2Cache
{
    const std::string image;
    const bool bootRom;
    const Addr tohost;
    DmaPort pollPort;
    EventFunctionWrapper pollRequest;
    EventFunctionWrapper pollResponse;
    Tick msipTick = 0;
    Tick hostIssue = 0;
    Tick hostReady = 0;
    uint64_t mailbox = 0;
    void scheduleGet(Tick issue);
    void completeGet();
    void loadImage();
    void transfer(Addr addr, unsigned size, bool write);
    void loadRange(Addr addr, Addr size);

  public:
    explicit RocketTsiCache(const RocketTsiCacheParams &p);
    Port &getPort(const std::string &name, PortID idx) override;
    uint64_t htifCommand() const;
    void resumeHtif();
    void startup() override;
};

} // namespace minor
} // namespace gem5

#endif
