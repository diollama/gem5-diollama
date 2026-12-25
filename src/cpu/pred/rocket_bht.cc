#include "cpu/pred/rocket_bht.hh"

#include "base/logging.hh"
#include "base/trace.hh"
#include "debug/Branch.hh"

namespace gem5::branch_prediction
{
namespace
{

constexpr unsigned
rocketIndex(Addr packet, uint8_t history)
{
    // BTB.scala: floor(sqrt(3) / 2 * 2^8) = 221. Take product bits 7:5.
    const Addr q = packet >> 2;
    return (q & 511) ^ ((q >> 9) & 3) ^ (((221 * history >> 5) & 7) << 6);
}

static_assert(rocketIndex(0x80002000, 0) == 0);
static_assert(rocketIndex(0x80002000, 0x80) == 256);
static_assert(rocketIndex(0x80002804, 0) == 0);

constexpr uint8_t
advance(uint8_t history, bool taken)
{
    return (taken << 7) | (history >> 1);
}

} // anonymous namespace

RocketBHT::RocketBHT(const RocketBHTParams &p)
    : ConditionalPredictor(p), hashHistory(p.hashHistory), history(p.numThreads)
{
    fatal_if(p.numEntries != table.size() || p.historyBits != 8 ||
             p.counterBits != 1 || !p.speculativeHistUpdate,
             "RocketBHT requires 512 one-bit entries and 8 speculative bits");
}

bool
RocketBHT::packetTaken(ThreadID tid, Addr packet) const
{
    const auto sampled = history[tid].read(packet, packetTiming);
    return table[rocketIndex(packet, hashHistory ? sampled : 0)];
}

Prediction
RocketBHT::lookup(ThreadID tid, Addr packet, void *&state)
{
    // Fetch2 supplies a decoded S2 packet. Its S1 read overlapped the
    // preceding packet's S2 advance, before that shift became visible.
    const auto sampled = history[tid].read(packet, packetTiming);
    const auto index = rocketIndex(packet, hashHistory ? sampled : 0);
    const bool direction = table[index];
    state = new Snapshot{packet, sampled, true, direction, history[tid]};
    DPRINTF(Branch, "BHT lookup packet=%#x history=%u index=%u value=%u\n",
            packet, unsigned(sampled), index, direction);
    return predictWithDefaultLatency(direction);
}

void
RocketBHT::updateHistories(ThreadID tid, Addr pc, bool uncond, bool taken,
                           Addr target, const StaticInstPtr &inst, void *&state)
{
    if (uncond) {
        const Addr packet = (pc + inst->size() - 2) & ~Addr(3);
        state = new Snapshot{packet, history[tid].read(packet, packetTiming),
                             false, false, history[tid]};
        history[tid].target = MaxAddr;
        return;
    }
    // Frontend.scala advances on the raw direction, even on a BTB miss.
    const auto *snapshot = static_cast<Snapshot *>(state);
    auto &pipe = history[tid];
    pipe.before = pipe.live;
    if (!packetTiming)
        pipe.overlap = clockEdge(Cycles(1));
    pipe.target = MaxAddr;
    pipe.live = advance(pipe.live, snapshot->direction);
}

void
RocketBHT::forwardTarget(ThreadID tid, Addr target)
{
    // S1 redirects on a BTB hit. The target packet has already sampled
    // history when S2 advances, even if Minor delivers its line later.
    history[tid].target = target & ~Addr(3);
}

void
RocketBHT::discardAccepted(ThreadID tid, void *&state)
{
    // An enqueued scan advanced history, but WB replay suppresses
    // training. The restarted packet does not overlap the old S2.
    history[tid].target = MaxAddr;
    delete static_cast<Snapshot *>(state);
    state = nullptr;
}

void
RocketBHT::squash(ThreadID tid, void *&state)
{
    auto *snapshot = static_cast<Snapshot *>(state);
    history[tid] = snapshot->prior;
    delete snapshot;
    state = nullptr;
}

void
RocketBHT::update(ThreadID tid, Addr pc, bool taken, void *&state,
                  bool squashed, const StaticInstPtr &inst, Addr target)
{
    auto *snapshot = static_cast<Snapshot *>(state);
    if (squashed) {
        // The correcting branch remains live until commit. Do not train
        // twice or shift unconditional jumps into the direction history.
        history[tid] = {};
        history[tid].live = snapshot->conditional ?
            advance(snapshot->history, taken) : snapshot->history;
        DPRINTF(Branch, "BHT recover pc=%#x history=%u\n",
                pc, unsigned(history[tid].live));
        return;
    }
    if (snapshot->conditional) {
        const auto index = rocketIndex(snapshot->packet,
                                       hashHistory ? snapshot->history : 0);
        table[index] = taken;
        DPRINTF(Branch, "BHT write packet=%#x history=%u index=%u value=%u\n",
                snapshot->packet, unsigned(snapshot->history), index, taken);
    }
    delete snapshot;
    state = nullptr;
}

} // namespace gem5::branch_prediction
