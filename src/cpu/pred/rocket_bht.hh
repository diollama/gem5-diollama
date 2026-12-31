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

#ifndef __CPU_PRED_ROCKET_BHT_HH__
#define __CPU_PRED_ROCKET_BHT_HH__

#include <bitset>
#include <cstdint>
#include <vector>

#include "cpu/pred/conditional.hh"
#include "params/RocketBHT.hh"

namespace gem5::branch_prediction
{

class RocketBHT : public ConditionalPredictor
{
  public:
    explicit RocketBHT(const RocketBHTParams &p);
    void usePacketTiming() { packetTiming = true; }
    void restart()
    {
        table.reset();
        history.assign(history.size(), {});
    }
    void forwardTarget(ThreadID tid, Addr target);
    void discardAccepted(ThreadID tid, void *&state);
    bool packetTaken(ThreadID tid, Addr packet) const;
    Prediction lookup(ThreadID tid, Addr pc, void *&history) override;
    void updateHistories(ThreadID tid, Addr pc, bool uncond, bool taken,
                         Addr target, const StaticInstPtr &inst,
                         void *&history) override;
    void squash(ThreadID tid, void *&history) override;
    void update(ThreadID tid, Addr pc, bool taken, void *&history,
                bool squashed, const StaticInstPtr &inst, Addr target) override;

  private:
    struct Pipeline
    {
        uint8_t live = 0;
        uint8_t before = 0;
        Tick overlap = 0;
        Addr target = MaxAddr;

        uint8_t read(Addr packet, bool packetTiming) const
        {
            // Frontend.scala:202-205,287-290: only the concurrent S1
            // packet samples the pre-advance value. Minor can deliver
            // that packet late, or look up a later hit a cycle early.
            return target == packet || (!packetTiming && overlap == curTick()) ?
                before : live;
        }
    };

    struct Snapshot
    {
        Addr packet;
        uint8_t history;
        bool conditional;
        bool direction;
        Pipeline prior;
    };

    std::bitset<512> table;
    const bool hashHistory;
    bool packetTiming = false;
    std::vector<Pipeline> history;
};

} // namespace gem5::branch_prediction

#endif
