#ifndef __CPU_MINOR_ROCKET_TSI_HH__
#define __CPU_MINOR_ROCKET_TSI_HH__

#include "mem/cache/cache.hh"
#include "mem/cache/replacement_policies/random_rp.hh"

namespace gem5
{

struct RocketTsiCacheParams;
struct RocketTsiRPParams;

namespace minor
{

class RocketTsiRP : public replacement_policy::Random
{
    const bool instruction;
    mutable uint16_t state = 1;
    void advance() const;

  public:
    explicit RocketTsiRP(const RocketTsiRPParams &p);
    void touch(const std::shared_ptr<replacement_policy::ReplacementData>
               &data) const override;
    ReplaceableEntry *getVictim(
        const ReplacementCandidates &candidates) const override;
};

class RocketTsiCache : public Cache
{
    const std::string image;
    const bool bootRom;
    void loadImage();
    void transfer(Addr addr, unsigned size, bool write);
    void loadRange(Addr addr, Addr size);

  public:
    explicit RocketTsiCache(const RocketTsiCacheParams &p);
    void startup() override;
};

} // namespace minor
} // namespace gem5

#endif
