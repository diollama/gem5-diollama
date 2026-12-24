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
    DPRINTF(BTB, "Rocket invalidate mask=%#x\n", active.to_ulong());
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
        DPRINTF(BTB, "Rocket invalidate mask=%#x\n", matches.to_ulong());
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
    const bool overlap = (last & ~Addr(3)) == redirect;
    redirect = MaxAddr;
    way = overlap ? readWay : findWay(last);
    if (way == Ways) {
        stats.misses[type]++;
        return {};
    }
    if (taken)
        replace(way);
    if (overlap)
        return BTBLookupResult(readTarget.get(), latency);
    auto &entry = entries[way];
    const Addr target = pages[entry.targetPage] | entry.offset;
    if (target != entry.target->instAddr())
        entry.target->set(target);
    return BTBLookupResult(entry.target.get(), latency);
}

void
RocketBTB::latchRead(Addr dest)
{
    redirect = dest & ~Addr(3);
    readWay = Ways;
    const unsigned page = findPage(dest);
    for (unsigned i = 0; i < Ways; ++i) {
        const auto &entry = entries[i];
        if (active[i] && entry.page == page &&
            entry.tag == (redirect & PageMask)) {
            readWay = i;
            set(readTarget, *entry.target);
            readTarget->set(pages[entry.targetPage] | entry.offset);
            break;
        }
    }
}

void
RocketBTB::begin(uint64_t sn)
{
    auto &scan = scans.emplace_back();
    scan.sn = sn;
    scan.priorPlru = plru;
    scan.priorActive = active;
    scan.priorPages = pages;
    scan.priorValid = pageValid;
    scan.priorNext = nextPage;
}

void
RocketBTB::finish(uint64_t sn)
{
    assert(!scans.empty() && scans.front().sn == sn);
    scans.pop_front();
}

void
RocketBTB::restore(Scan &scan)
{
    plru = scan.priorPlru;
    active = scan.priorActive;
    if (scan.victim != Ways) {
        pages = scan.priorPages;
        pageValid = scan.priorValid;
        nextPage = scan.priorNext;
        entries[scan.victim] = std::move(scan.displaced);
        DPRINTF(BTB, "Rocket cancel sn=%llu way=%u plru=%#x\n",
                scan.sn, scan.victim, plru);
    }
}

void
RocketBTB::resolve(uint64_t sn, const PCStateBase &target, bool taken)
{
    redirect = MaxAddr;
    auto branch = scans.rbegin();
    while (branch != scans.rend() && branch->sn > sn)
        ++branch;
    if (branch == scans.rend() || branch->sn != sn)
        return;

    // A cold S2 redirect consumes an extra packet. A redirect learned
    // in S1 does not. MEM correction wins over the simultaneous S2 scan
    // only when MEM actually owns the BTB port (RocketCore.scala:934).
    uint64_t age = 0;
    auto previous = branch;
    bool wrongPath = false;
    bool portBusy = taken;
    for (auto i = branch; i != scans.rbegin(); ) {
        --i;
        age += i->sn - previous->sn + (previous->victim != Ways);
        wrongPath |= previous->unknown;
        i->keep = !wrongPath && age <= 2;
        i->collision = age == 2;
        portBusy |= i->collision && i->keep && i->victim != Ways;
        // wrong_path disables the frontend scanner, not BTB.scala's
        // registered S1 response. An earlier taken hit still touches
        // PLRU. On the write edge the single port gives updates priority.
        i->keepResponse = age <= 2 || (age == 3 && !portBusy);
        i->resolved = true;
        previous = i;
    }
    for (auto i = scans.rbegin(); i != branch; ++i) {
        if (!i->keep) {
            if (i->keepResponse && i->victim == Ways)
                break;
            restore(*i);
            continue;
        }
        if (i->victim != Ways && i->collision) {
            auto inst = entries[i->victim].inst;
            restore(*i);
            if (!taken) {
                DPRINTF(BTB, "Rocket redirected scan sn=%llu\n", i->sn);
                install(i->last, target, getBranchType(inst), inst, Ways);
            }
        }
        break;
    }
}

bool
RocketBTB::discard(uint64_t sn)
{
    assert(!scans.empty() && scans.back().sn == sn);
    auto &scan = scans.back();
    const bool keep = scan.keep;
    if (!scan.resolved) {
        redirect = MaxAddr;
        restore(scan);
    }
    scans.pop_back();
    return keep;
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
                   StaticInstPtr inst, unsigned way, bool scan)
{
    stats.updates[type]++;
    const Addr dest = target.instAddr();
    latchRead(dest);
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
    if (scan) {
        auto &pending = scans.back();
        pending.victim = way;
        pending.last = last;
        pending.displaced = std::move(entry);
    }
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
