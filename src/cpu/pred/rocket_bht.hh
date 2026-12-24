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
    void forwardTarget(ThreadID tid, Addr target);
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

        uint8_t read(Tick now, Addr packet) const
        {
            return overlap == now || target == packet ? before : live;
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
    std::vector<Pipeline> history;
};

} // namespace gem5::branch_prediction

#endif
