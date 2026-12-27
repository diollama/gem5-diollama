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
