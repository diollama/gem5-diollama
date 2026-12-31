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

#ifndef __CPU_PRED_ROCKET_BTB_HH__
#define __CPU_PRED_ROCKET_BTB_HH__

#include <array>
#include <bitset>
#include <deque>

#include "cpu/pred/btb.hh"
#include "params/RocketBTB.hh"

namespace gem5::branch_prediction
{

class RocketBTB : public BranchTargetBuffer
{
  public:
    static constexpr unsigned Ways = 28;
    explicit RocketBTB(const RocketBTBParams &p);
    void memInvalidate() override;
    void restart();
    bool valid(ThreadID tid, Addr pc) override;
    const StaticInstPtr getInst(ThreadID tid, Addr pc) override;
    const BTBLookupResult lookup(ThreadID tid, Addr pc, BranchType type) override;
    void update(ThreadID tid, Addr pc, const PCStateBase &target,
                BranchType type, StaticInstPtr inst) override;

    const BTBLookupResult predict(Addr last, BranchType type, bool taken,
                                  unsigned &way, bool compressed = false,
                                  bool s1 = false);
    void endPacketCycle();
    void begin(uint64_t sn);
    void killedRead(uint64_t sn, Addr packet, bool direction);
    unsigned nextPacketWay(Addr packet);
    bool packetHit(Addr packet) const;
    const StaticInstPtr packetInst(unsigned way) const
    { return way == Ways ? nullptr : entries[way].inst; }
    Addr unknownTarget(Addr s1, unsigned way, bool taken);
    void finish(uint64_t sn);
    void resolve(uint64_t sn, const PCStateBase &target, bool taken);
    bool discard(uint64_t sn);
    void install(Addr last, const PCStateBase &target, BranchType type,
                 StaticInstPtr inst, unsigned way, bool scan = false,
                 uint64_t clearSn = 0);

  private:
    static constexpr unsigned Pages = 6;
    static constexpr Addr PageMask = (1 << 14) - 1;
    struct Entry
    {
        Addr tag = 0;
        Addr offset = 0;
        unsigned page = 0;
        unsigned targetPage = 0;
        unsigned slot = 0;
        StaticInstPtr inst;
        std::unique_ptr<PCStateBase> target;
    };

    std::array<Entry, Ways> entries;
    std::bitset<Ways> active;
    std::array<Addr, Pages> pages{};
    std::bitset<Pages> pageValid;
    unsigned nextPage = 0;
    uint32_t plru = 0;
    // BTB.scala's Pipe(io.resp) is independent of the instruction's
    // speculative history. A killed S2 still had a real S1 read.
    unsigned s1Touch = ~0U;
    unsigned registeredTouch = ~0U;

    // Fetch2 may run beyond the two packets between ID and MEM. Keep
    // only the overwritten way and page metadata, not a second BTB.
    struct Scan
    {
        uint64_t sn;
        uint32_t priorPlru;
        std::bitset<Ways> priorActive;
        std::array<Addr, Pages> priorPages;
        std::bitset<Pages> priorValid;
        unsigned priorNext;
        unsigned victim = Ways;
        unsigned killedWay = Ways;
        Entry displaced;
        Addr last = 0;
        bool keep = false;
        bool keepResponse = false;
        bool unknown = false;
        bool resolved = false;
        bool collision = false;
    };
    std::deque<Scan> scans;

    // The redirected packet's S1 read overlaps the pipelined BTB write.
    Addr redirect = MaxAddr;
    unsigned readWay = Ways;
    std::unique_ptr<PCStateBase> readTarget;
    void restore(Scan &scan);
    void latchRead(Addr dest);
    unsigned findPage(Addr pc) const;
    struct Matches
    {
        std::bitset<Ways> mask;
        unsigned way = Ways;
    };
    Matches match(Addr packet) const;
    unsigned findWay(Addr last, bool checkSlot = true);
    unsigned replace(unsigned touch = ~0U);
};

} // namespace gem5::branch_prediction
#endif
