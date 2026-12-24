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
    bool valid(ThreadID tid, Addr pc) override;
    const StaticInstPtr getInst(ThreadID tid, Addr pc) override;
    const BTBLookupResult lookup(ThreadID tid, Addr pc, BranchType type) override;
    void update(ThreadID tid, Addr pc, const PCStateBase &target,
                BranchType type, StaticInstPtr inst) override;

    const BTBLookupResult predict(Addr last, BranchType type, bool taken,
                                  unsigned &way);
    void begin(uint64_t sn);
    void unknownTarget() { scans.back().unknown = true; }
    void finish(uint64_t sn);
    void resolve(uint64_t sn, const PCStateBase &target, bool taken);
    bool discard(uint64_t sn);
    void install(Addr last, const PCStateBase &target, BranchType type,
                 StaticInstPtr inst, unsigned way, bool scan = false);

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
    unsigned findWay(Addr last);
    unsigned replace(unsigned touch = Ways);
};

} // namespace gem5::branch_prediction
#endif
