/*
 * Copyright (c) 2026 Jung Youngshin
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met: redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer;
 * redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution;
 * neither the name of the copyright holders nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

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
