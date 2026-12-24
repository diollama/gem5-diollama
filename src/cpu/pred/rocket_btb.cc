#include "cpu/pred/rocket_btb.hh"

#include "base/intmath.hh"
#include "base/logging.hh"
#include "base/trace.hh"
#include "debug/BTB.hh"

namespace gem5::branch_prediction
{

RocketBTB::RocketBTB(const RocketBTBParams &p) : BranchTargetBuffer(p)
{
    fatal_if(p.numEntries != Ways || p.associativity != Ways ||
             p.numThreads != 1, "RocketBTB requires one 28-way set per core");
}

void
RocketBTB::memInvalidate()
{
    active.reset();
}

unsigned
RocketBTB::findPage(Addr pc) const
{
    for (unsigned i = 0; i < Pages; ++i) {
        if (pageValid[i] && pages[i] == (pc & ~PageMask))
            return i;
    }
    return Pages;
}

unsigned
RocketBTB::findWay(Addr last)
{
    // BTB.scala: detect duplicate low tags before qualifying the page.
    const Addr tag = last & PageMask & ~Addr(3);
    std::bitset<Ways> matches;
    unsigned way = Ways;
    for (unsigned i = 0; i < Ways; ++i) {
        if (active[i] && entries[i].tag == tag) {
            matches.set(i);
            way = i;
        }
    }
    if (matches.count() > 1) {
        active &= ~matches;
        return Ways;
    }
    if (way == Ways || entries[way].page != findPage(last))
        return Ways;
    if (entries[way].slot != ((last >> 1) & 1)) {
        if (last & 2)
            memInvalidate();
        return Ways;
    }
    return way;
}

// Replacement.scala PseudoLRU. The low subtree is a power of two;
// the 28-way root splits into 16 and 12, not two 14-way halves.
unsigned
RocketBTB::replace(unsigned touch)
{
    unsigned way = 0, offset = 0;
    for (unsigned size = Ways; size > 1; ) {
        const unsigned half = 1U << (ceilLog2(size) - 1);
        const unsigned bit = 1U << (offset + size - 2);
        const bool high = touch == Ways ? (plru & bit) : (touch & half);
        if (touch != Ways)
            plru = high ? plru & ~bit : plru | bit;
        if (high) {
            way += half;
            offset += half - 1;
            size -= half;
        } else {
            size = half;
        }
    }
    return way;
}

bool
RocketBTB::valid(ThreadID tid, Addr pc)
{
    return findWay(pc) != Ways;
}

const StaticInstPtr
RocketBTB::getInst(ThreadID tid, Addr pc)
{
    const auto way = findWay(pc);
    return way == Ways ? nullptr : entries[way].inst;
}

const BTBLookupResult
RocketBTB::lookup(ThreadID tid, Addr pc, BranchType type)
{
    unsigned way;
    return predict(pc, type, true, way);
}

const BTBLookupResult
RocketBTB::predict(Addr last, BranchType type, bool taken, unsigned &way)
{
    stats.lookups[type]++;
    way = findWay(last);
    if (way == Ways) {
        stats.misses[type]++;
        return {};
    }
    if (taken)
        replace(way);
    auto &entry = entries[way];
    const Addr target = pages[entry.targetPage] | entry.offset;
    if (target != entry.target->instAddr())
        entry.target->set(target);
    return BTBLookupResult(entry.target.get(), latency);
}

void
RocketBTB::update(ThreadID tid, Addr pc, const PCStateBase &target,
                  BranchType type, StaticInstPtr inst)
{
    const Addr last = inst ? pc + inst->size() - 2 : pc;
    install(last, target, type, inst, findWay(last));
}

void
RocketBTB::install(Addr last, const PCStateBase &target, BranchType type,
                   StaticInstPtr inst, unsigned way)
{
    stats.updates[type]++;
    const Addr dest = target.instAddr();
    unsigned src = findPage(last), dst = findPage(dest);
    unsigned allocated = 0;
    if (src == Pages) {
        src = dst == Pages ? nextPage : (dst + 1) % Pages;
        pages[src] = last & ~PageMask;
        pageValid.set(src);
        ++allocated;
    }
    if (dst == Pages) {
        if (pages[src] == (dest & ~PageMask)) {
            dst = src;
        } else {
            dst = (src + 1) % Pages;
            pages[dst] = dest & ~PageMask;
            pageValid.set(dst);
            ++allocated;
        }
    }
    nextPage = (nextPage + allocated) % Pages;
    if (way == Ways)
        way = replace();
    replace(way);
    auto &entry = entries[way];
    entry.tag = last & PageMask & ~Addr(3);
    entry.slot = (last >> 1) & 1;
    entry.page = src;
    entry.targetPage = dst;
    entry.offset = dest & PageMask;
    entry.inst = inst;
    set(entry.target, target);
    active.set(way);
    DPRINTF(BTB, "Rocket install last=%#x target=%#x way=%u plru=%#x\n",
            last, dest, way, plru);
}

} // namespace gem5::branch_prediction
