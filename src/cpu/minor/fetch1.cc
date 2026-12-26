/*
 * Copyright (c) 2013-2014 ARM Limited
 * All rights reserved
 *
 * The license below extends only to copyright in the software and shall
 * not be construed as granting a license to any other intellectual
 * property including but not limited to intellectual property relating
 * to a hardware implementation of the functionality of the software
 * licensed hereunder.  You may use the software subject to the license
 * terms below provided that you ensure that this notice is replicated
 * unmodified and in its entirety in all distributions of the software,
 * modified or unmodified, in source code or in binary form.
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

#include "cpu/minor/fetch1.hh"

#include <cstring>
#include <iomanip>
#include <optional>
#include <sstream>

#include "arch/generic/decoder.hh"
#include "base/cast.hh"
#include "base/compiler.hh"
#include "base/logging.hh"
#include "base/trace.hh"
#include "cpu/minor/pipeline.hh"
#include "debug/Drain.hh"
#include "debug/Fetch.hh"
#include "debug/MinorTrace.hh"
#include "mem/cache/base.hh"
#include "mem/cache/tags/base.hh"
#include "params/BaseCache.hh"
#include "sim/probe/probe.hh"

namespace gem5
{

namespace minor
{

struct Fetch1::RocketPackets
{
    using Listener = ProbeListenerArg<RocketPackets, CacheAccessProbeArg>;
    BaseCache &cache;
    BaseTags &tags;
    ProbeListenerPtr<Listener> listener;

    // The normal hit path uses the timing response and F1->F2 latch.
    // A miss still has packet stages, independent of the line transaction.
    struct Miss
    {
        Addr pc;
        unsigned nonSpec;
    };
    std::unique_ptr<FetchRequest> s1;
    std::optional<Miss> s2;
    std::optional<Addr> replay;
    std::optional<Cycles> wb;
    std::optional<Addr> restarted;
    std::unique_ptr<FetchRequest> owner;
    std::optional<Tick> ready;
    bool killed = false;

    explicit RocketPackets(BaseCache &icache)
        : cache(icache),
          tags(*dynamic_cast<const BaseCacheParams &>(icache.params()).tags),
          listener(cache.getProbeManager()->connect<Listener>(
              this, "Fill", &RocketPackets::onFill))
    {}

    void
    onFill(const CacheAccessProbeArg &arg)
    {
        const auto *pkt = arg.pkt;
        auto *block = tags.findBlock({pkt->getAddr(), pkt->isSecure()});
        if (!block)
            return;
        if (owner && owner->request->isSecure() == pkt->isSecure() &&
            owner->request->getPaddr() / cache.getBlockSize() ==
                pkt->getAddr() / cache.getBlockSize())
            ready = block->getWhenReady();
        DPRINTFS(Fetch, (&cache), "Rocket Fill line=%#x payload=%llu ready=%llu\n",
                pkt->getAddr(), pkt->payloadDelay, block->getWhenReady());
    }
};

Fetch1::~Fetch1() = default;

Fetch1::Fetch1(const std::string &name_,
    MinorCPU &cpu_,
    const BaseMinorCPUParams &params,
    Latch<BranchData>::Output inp_,
    Latch<ForwardLineData>::Input out_,
    Latch<BranchData>::Output prediction_,
    Fetch2 &fetch2_) :
    Named(name_),
    cpu(cpu_),
    inp(inp_),
    out(out_),
    prediction(prediction_),
    nextStageReserve(fetch2_.inputBuffer),
    fetch2(fetch2_),
    icachePort(name_ + ".icache_port", *this, cpu_),
    lineSnap(params.fetch1LineSnapWidth),
    maxLineWidth(params.fetch1LineWidth),
    fetchLimit(params.fetch1FetchLimit),
    redirectUnderMiss(params.fetch1RedirectUnderMiss),
    rocketFetch(params.executeRocketMemory),
    replayMiss(rocketFetch && params.branchPred->usesRocketPackets() &&
               params.numThreads == 1 && maxLineWidth == 4 && lineSnap == 4),
    fetchInfo(params.numThreads),
    threadPriority(0),
    requests(name_ + ".requests", "lines", params.fetch1FetchLimit),
    transfers(name_ + ".transfers", "lines", params.fetch1FetchLimit),
    icacheState(IcacheRunning),
    lineSeqNum(InstId::firstLineSeqNum),
    numFetchesInMemorySystem(0),
    numFetchesInITLB(0)
{
    for (auto &info: fetchInfo)
        info.pc.reset(params.isa[0]->newPCState());

    if (lineSnap == 0) {
        lineSnap = cpu.cacheLineSize();
        DPRINTF(Fetch, "lineSnap set to cache line size of: %d\n",
            lineSnap);
    }

    if (maxLineWidth == 0) {
        maxLineWidth = cpu.cacheLineSize();
        DPRINTF(Fetch, "maxLineWidth set to cache line size of: %d\n",
            maxLineWidth);
    }

    size_t inst_size = cpu.threads[0]->decoder->moreBytesSize();

    /* These assertions should be copied to the Python config. as well */
    if ((lineSnap % inst_size) != 0) {
        fatal("%s: fetch1LineSnapWidth must be a multiple "
            "of the inst width (%d)\n", name_,
            inst_size);
    }

    if ((maxLineWidth >= lineSnap && (maxLineWidth % inst_size)) != 0) {
        fatal("%s: fetch1LineWidth must be a multiple of"
            " the inst width (%d), and >= fetch1LineSnapWidth (%d)\n",
            name_, inst_size, lineSnap);
    }

    if (fetchLimit < 1) {
        fatal("%s: fetch1FetchLimit must be >= 1 (%d)\n", name_,
            fetchLimit);
    }
}

inline ThreadID
Fetch1::getScheduledThread()
{
    /* Select thread via policy. */
    std::vector<ThreadID> priority_list;

    switch (cpu.threadPolicy) {
      case enums::SingleThreaded:
        priority_list.push_back(0);
        break;
      case enums::RoundRobin:
        priority_list = cpu.roundRobinPriority(threadPriority);
        break;
      case enums::Random:
        priority_list = cpu.randomPriority();
        break;
      default:
        panic("Unknown fetch policy");
    }

    for (auto tid : priority_list) {
        if (cpu.getContext(tid)->status() == ThreadContext::Active &&
            !fetchInfo[tid].blocked &&
            fetchInfo[tid].state == FetchRunning) {
            threadPriority = tid;
            return tid;
        }
    }

   return InvalidThreadID;
}

void
Fetch1::fetchLine(ThreadID tid)
{
    if (replayMiss && !packets) {
        auto &peer = icachePort.getPeer();
        auto name = peer.name();
        name.resize(name.rfind('.'));
        auto *cache = dynamic_cast<BaseCache *>(SimObject::find(name.c_str()));
        fatal_if(!cache || &cache->getPort("cpu_side") != &peer,
                 "Rocket fetch requires a directly attached I$");
        const auto &p = dynamic_cast<const BaseCacheParams &>(cache->params());
        fatal_if(p.tag_latency != 1 || p.data_latency != 1 ||
                 p.sequential_access || cache->clockPeriod() != cpu.clockPeriod(),
                 "Rocket packet fetch requires a one-cycle I-cache hit");
        packets = std::make_unique<RocketPackets>(*cache);
    }
    /* Reference the currently used thread state. */
    Fetch1ThreadInfo &thread = fetchInfo[tid];

    /* If line_offset != 0, a request is pushed for the remainder of the
     * line. */
    /* Use a lower, sizeof(MachInst) aligned address for the fetch */
    Addr aligned_pc = thread.fetchAddr & ~((Addr) lineSnap - 1);
    unsigned int line_offset = aligned_pc % lineSnap;
    unsigned int request_size = maxLineWidth - line_offset;

    /* Fill in the line's id */
    InstId request_id(tid,
        thread.streamSeqNum, thread.predictionSeqNum,
        lineSeqNum);

    FetchRequestPtr request = new FetchRequest(*this, request_id,
            thread.fetchAddr);
    if (replayMiss) {
        request->speculative = nonSpecPackets == 0;
        if (nonSpecPackets)
            --nonSpecPackets;
    }

    DPRINTF(Fetch, "Inserting fetch into the fetch queue "
        "%s addr: 0x%x pc: %s line_offset: %d request_size: %d\n",
        request_id, aligned_pc, thread.fetchAddr, line_offset, request_size);

    request->request->setContext(cpu.threads[tid]->getTC()->contextId());
    request->request->setVirt(
        aligned_pc, request_size, Request::INST_FETCH, cpu.instRequestorId(),
        /* I've no idea why we need the PC, but give it */
        thread.fetchAddr);

    DPRINTF(Fetch, "Submitting ITLB request\n");
    numFetchesInITLB++;

    request->state = FetchRequest::InTranslation;

    /* Reserve space in the queues upstream of requests for results */
    transfers.reserve();
    requests.push(request);

    /* Submit the translation request.  The response will come
     *  through finish/markDelayed on this request as it bears
     *  the Translation interface */
    cpu.threads[request->id.threadId]->mmu->translateTiming(
        request->request,
        cpu.getContext(request->id.threadId),
        request, BaseMMU::Execute);

    lineSeqNum++;

    /* Step the PC for the next line onto the line aligned next address.
     * Note that as instructions can span lines, this PC is only a
     * reliable 'new' PC if the next line has a new stream sequence number. */
    thread.fetchAddr = aligned_pc + request_size;
}

std::ostream &
operator <<(std::ostream &os, Fetch1::IcacheState state)
{
    switch (state) {
      case Fetch1::IcacheRunning:
        os << "IcacheRunning";
        break;
      case Fetch1::IcacheNeedsRetry:
        os << "IcacheNeedsRetry";
        break;
      default:
        os << "IcacheState-" << static_cast<int>(state);
        break;
    }
    return os;
}

void
Fetch1::FetchRequest::makePacket()
{
    /* Make the necessary packet for a memory transaction */
    packet = new Packet(request, MemCmd::ReadReq);
    packet->allocate();

    /* This FetchRequest becomes SenderState to allow the response to be
     *  identified */
    packet->pushSenderState(this);
}

void
Fetch1::FetchRequest::finish(const Fault &fault_, const RequestPtr &request_,
                             ThreadContext *tc, BaseMMU::Mode mode)
{
    fault = fault_;

    state = Translated;
    fetch.handleTLBResponse(this);

    /* Let's try and wake up the processor for the next cycle */
    fetch.cpu.wakeupOnEvent(Pipeline::Fetch1StageId);
}

void
Fetch1::handleTLBResponse(FetchRequestPtr response)
{
    numFetchesInITLB--;

    if (response->fault != NoFault) {
        DPRINTF(Fetch, "Fault in address ITLB translation: %s, "
            "paddr: 0x%x, vaddr: 0x%x\n",
            response->fault->name(),
            (response->request->hasPaddr() ?
                response->request->getPaddr() : 0),
            response->request->getVaddr());

        if (debug::MinorTrace)
            minorTraceResponseLine(name(), response);
    } else {
        DPRINTF(Fetch, "Got ITLB response\n");
    }

    response->state = FetchRequest::Translated;

    tryToSendToTransfers(response);
}

Fetch1::FetchRequest::~FetchRequest()
{
    if (packet)
        delete packet;
}

bool
Fetch1::stageMiss(FetchRequestPtr request)
{
    auto &p = *packets;
    const auto &req = request->request;
    const Addr address = req->getPaddr();
    const bool filling = p.owner &&
        p.owner->request->isSecure() == req->isSecure() &&
        p.owner->request->getPaddr() / cpu.cacheLineSize() ==
            address / cpu.cacheLineSize();
    if (!p.s2 && filling && p.owner->isComplete() && !p.ready &&
        !p.killed && p.owner->pc == request->pc) {
        // No allocated tag on an uncached or error response. Use the
        // existing request's reservation and do not repeat a device read.
        request->packet = p.owner->packet;
        p.owner->packet = nullptr;
        p.owner.reset();
        request->state = FetchRequest::Complete;
        moveFromRequestsToTransfers(request);
        return true;
    }
    if (!p.s2 && !filling && p.cache.inCache(address, req->isSecure())) {
        if (p.restarted == request->pc) {
            restartedLine = request->id.lineSeqNum;
            p.restarted.reset();
        }
        return false;
    }

    // The younger S1 behind a replay is killed without sending a second
    // physical transaction. Both packets keep their own FQ reservations.
    assert(!p.s1 && requests.front() == request);
    requests.pop();
    transfers.freeReservation();
    p.s1.reset(request);
    cpu.wakeupOnEvent(Pipeline::Fetch1StageId);
    return true;
}

void
Fetch1::advancePackets(bool olderInID)
{
    auto &p = *packets;
    auto &thread = fetchInfo[0];
    auto &fq = nextStageReserve[0];

    // ICache.scala:383-391,423. The last refill beat owns the tag port.
    // BaseCache::handleFill includes fillLatency in getWhenReady(), so
    // that tick is the first available lookup, not the last busy beat.
    // The original response is a wakeup, never an instruction packet.
    if (p.owner && p.owner->isComplete() &&
        (p.ready ? curTick() >= *p.ready : p.killed)) {
        p.owner.reset();
        p.ready.reset();
        p.killed = false;
    }

    if (p.s2) {
        if (p.s1) {
            fq.freeReservation();
            p.s1.reset();
        }
        const auto miss = *p.s2;
        p.s2.reset();
        fq.freeReservation();
        if (miss.nonSpec) {
            thread.fetchAddr = miss.pc;
            nonSpecPackets = miss.nonSpec;
            p.restarted = miss.pc;
            DPRINTF(Fetch, "Rocket S2 retry pc=%#x\n", miss.pc);
        } else {
            p.replay = miss.pc;
            DPRINTF(Fetch, "Rocket speculative miss pc=%#x\n", miss.pc);
        }
    } else if (p.s1) {
        const unsigned depth = p.s1->speculative ? 0 : nonSpecPackets + 1;
        p.s2 = RocketPackets::Miss{p.s1->pc, depth};
        // Frontend.scala:174-175: assume chicken CSR 0x7c1 remains at
        // reset (0x208, bit 3 disables speculative I-cache refills).
        if (depth && !p.owner && icacheState != IcacheNeedsRetry) {
            p.owner = std::move(p.s1);
            p.owner->makePacket();
            tryToSend(p.owner.get());
        } else {
            p.s1.reset();
        }
    }

    if (p.replay) {
        // A replay is an ID token, not an I$ access. Once admitted it
        // traverses EX, MEM and WB. Older redirects cancel the token.
        if (!p.wb && !olderInID)
            p.wb = cpu.curCycle() + Cycles(3);
        if (p.wb && cpu.curCycle() >= *p.wb) {
            thread.fetchAddr = *p.replay;
            if (const auto *pc = fetch2.partialReplayPC(0, *p.replay)) {
                set(thread.pc, *pc);
                thread.fetchAddr = pc->instAddr();
            }
            nonSpecPackets = 2;
            DPRINTF(Fetch, "Rocket WB replay pc=%#x\n", thread.fetchAddr);
            p.replay.reset();
            p.wb.reset();
        }
    }
    thread.blocked = !fq.canReserve() || p.replay ||
                     icacheState == IcacheNeedsRetry;
    if (p.owner || p.s2 || p.replay)
        cpu.wakeupOnEvent(Pipeline::Fetch1StageId);
}

void
Fetch1::tryToSendToTransfers(FetchRequestPtr request)
{
    if (!requests.empty() && requests.front() != request) {
        DPRINTF(Fetch, "Fetch not at front of requests queue, can't"
            " issue to memory\n");
        return;
    }

    if (request->state == FetchRequest::InTranslation) {
        DPRINTF(Fetch, "Fetch still in translation, not issuing to"
            " memory\n");
        return;
    }

    if (request->isDiscardable() || request->fault != NoFault) {
        /* Discarded and faulting requests carry on through transfers
         *  as Complete/packet == NULL */

        request->state = FetchRequest::Complete;
        moveFromRequestsToTransfers(request);

        /* Wake up the pipeline next cycle as there will be no event
         *  for this queue->queue transfer */
        cpu.wakeupOnEvent(Pipeline::Fetch1StageId);
    } else if (request->state == FetchRequest::Translated) {
        if (packets && stageMiss(request))
            return;
        if (!request->packet)
            request->makePacket();

        /* Ensure that the packet won't delete the request */
        assert(request->packet->needsResponse());

        if (tryToSend(request))
            moveFromRequestsToTransfers(request);
    } else {
        DPRINTF(Fetch, "Not advancing line fetch\n");
    }
}

void
Fetch1::moveFromRequestsToTransfers(FetchRequestPtr request)
{
    assert(!requests.empty() && requests.front() == request);

    requests.pop();
    transfers.push(request);
}

bool
Fetch1::tryToSend(FetchRequestPtr request)
{
    bool ret = false;

    if (icachePort.sendTimingReq(request->packet)) {
        /* Invalidate the fetch_requests packet so we don't
         *  accidentally fail to deallocate it (or use it!)
         *  later by overwriting it */
        request->packet = NULL;
        request->state = FetchRequest::RequestIssuing;
        request->sent = cpu.curCycle();
        numFetchesInMemorySystem++;

        ret = true;

        DPRINTF(Fetch, "Issued fetch request to memory: %s\n",
            request->id);
    } else {
        /* Needs to be resent, wait for that */
        icacheState = IcacheNeedsRetry;

        DPRINTF(Fetch, "Line fetch needs to retry: %s\n",
            request->id);
    }

    return ret;
}

void
Fetch1::stepQueues()
{
    IcacheState old_icache_state = icacheState;

    switch (icacheState) {
      case IcacheRunning:
        /* Move ITLB results on to the memory system */
        if (!requests.empty()) {
            tryToSendToTransfers(requests.front());
        }
        break;
      case IcacheNeedsRetry:
        break;
    }

    if (icacheState != old_icache_state) {
        DPRINTF(Fetch, "Step in state %s moving to state %s\n",
            old_icache_state, icacheState);
    }
}

void
Fetch1::popAndDiscard(FetchQueue &queue)
{
    if (!queue.empty()) {
        delete queue.front();
        queue.pop();
    }
}

unsigned int
Fetch1::numInFlightFetches()
{
    return requests.occupiedSpace() +
        transfers.occupiedSpace();
}

/** Print the appropriate MinorLine line for a fetch response */
void
Fetch1::minorTraceResponseLine(const std::string &name,
    Fetch1::FetchRequestPtr response) const
{
    const RequestPtr &request = response->request;

    if (response->packet && response->packet->isError()) {
        minorLine(*this, "id=F;%s vaddr=0x%x fault=\"error packet\"\n",
            response->id, request->getVaddr());
    } else if (response->fault != NoFault) {
        minorLine(*this, "id=F;%s vaddr=0x%x fault=\"%s\"\n",
            response->id, request->getVaddr(), response->fault->name());
    } else {
        minorLine(*this, "id=%s size=%d vaddr=0x%x paddr=0x%x\n",
            response->id, request->getSize(),
            request->getVaddr(), request->getPaddr());
    }
}

bool
Fetch1::recvTimingResp(PacketPtr response)
{
    DPRINTF(Fetch, "recvTimingResp %d\n", numFetchesInMemorySystem);

    /* Only push the response if we didn't change stream?  No,  all responses
     *  should hit the responses queue.  It's the job of 'step' to throw them
     *  away. */
    FetchRequestPtr fetch_request = safe_cast<FetchRequestPtr>
        (response->popSenderState());

    /* Fixup packet in fetch_request as this may have changed */
    assert(!fetch_request->packet);
    fetch_request->packet = response;

    numFetchesInMemorySystem--;
    fetch_request->state = FetchRequest::Complete;

    if (debug::MinorTrace)
        minorTraceResponseLine(name(), fetch_request);

    if (response->isError()) {
        DPRINTF(Fetch, "Received error response packet: %s\n",
            fetch_request->id);
    }
    if (fetch_request == discardedRefill) {
        delete fetch_request;
        discardedRefill = nullptr;
    }

    /* We go to idle even if there are more things to do on the queues as
     *  it's the job of step to actually step us on to the next transaction */

    /* Let's try and wake up the processor for the next cycle to move on
     *  queues */
    cpu.wakeupOnEvent(Pipeline::Fetch1StageId);

    /* Never busy */
    return true;
}

void
Fetch1::recvReqRetry()
{
    DPRINTF(Fetch, "recvRetry\n");
    assert(icacheState == IcacheNeedsRetry);
    if (packets && packets->owner &&
        packets->owner->state == FetchRequest::Translated) {
        icacheState = IcacheRunning;
        if (packets->killed) {
            packets->owner.reset();
            packets->killed = false;
        } else {
            tryToSend(packets->owner.get());
        }
        cpu.wakeupOnEvent(Pipeline::Fetch1StageId);
        return;
    }
    assert(!requests.empty());

    FetchRequestPtr retryRequest = requests.front();

    icacheState = IcacheRunning;

    if (tryToSend(retryRequest))
        moveFromRequestsToTransfers(retryRequest);
}

std::ostream &
operator <<(std::ostream &os, Fetch1::FetchState state)
{
    switch (state) {
      case Fetch1::FetchHalted:
        os << "FetchHalted";
        break;
      case Fetch1::FetchWaitingForPC:
        os << "FetchWaitingForPC";
        break;
      case Fetch1::FetchRunning:
        os << "FetchRunning";
        break;
      default:
        os << "FetchState-" << static_cast<int>(state);
        break;
    }
    return os;
}

void
Fetch1::changeStream(const BranchData &branch)
{
    Fetch1ThreadInfo &thread = fetchInfo[branch.threadId];

    updateExpectedSeqNums(branch);

    if (packets) {
        auto &p = *packets;
        if (p.s1)
            nextStageReserve[0].freeReservation();
        if (p.s2)
            nextStageReserve[0].freeReservation();
        p.s1.reset();
        p.s2.reset();
        p.replay.reset();
        p.wb.reset();
        p.restarted.reset();
        p.killed = bool(p.owner);
    }

    if (redirectUnderMiss && !discardedRefill && !transfers.empty()) {
        auto head = transfers.front();
        if (head->state == FetchRequest::RequestIssuing &&
            head->id.threadId == branch.threadId &&
            (head->id.streamSeqNum != thread.streamSeqNum ||
             head->id.predictionSeqNum != thread.predictionSeqNum)) {
            discardedRefill = head;
            transfers.pop();
            nextStageReserve[branch.threadId].freeReservation();
        }
    }

    /* Start fetching again if we were stopped */
    switch (branch.reason) {
      case BranchData::SuspendThread:
        {
            if (thread.wakeupGuard) {
                DPRINTF(Fetch, "Not suspending fetch due to guard: %s\n",
                                branch);
            } else {
                DPRINTF(Fetch, "Suspending fetch: %s\n", branch);
                thread.state = FetchWaitingForPC;
            }
        }
        break;
      case BranchData::HaltFetch:
        DPRINTF(Fetch, "Halting fetch\n");
        thread.state = FetchHalted;
        break;
      default:
        DPRINTF(Fetch, "Changing stream on branch: %s\n", branch);
        thread.state = FetchRunning;
        break;
    }
    set(thread.pc, branch.target);
    thread.fetchAddr = thread.pc->instAddr();
    nonSpecPackets = 0;
}

void
Fetch1::updateExpectedSeqNums(const BranchData &branch)
{
    Fetch1ThreadInfo &thread = fetchInfo[branch.threadId];

    DPRINTF(Fetch, "Updating streamSeqNum from: %d to %d,"
        " predictionSeqNum from: %d to %d\n",
        thread.streamSeqNum, branch.newStreamSeqNum,
        thread.predictionSeqNum, branch.newPredictionSeqNum);

    /* Change the stream */
    thread.streamSeqNum = branch.newStreamSeqNum;
    /* Update the prediction.  Note that it's possible for this to
     *  actually set the prediction to an *older* value if new
     *  predictions have been discarded by execute */
    thread.predictionSeqNum = branch.newPredictionSeqNum;
}

bool
Fetch1::missingSuccessor(const MinorDynInstPtr &inst)
{
    // A speculative miss can deliver a replay PC. After a refill,
    // the first sequential packet is still non-speculative (Frontend
    // s0_speculative); a second miss leaves IBuf without even that PC.
    if (restartedLine != inst->id.lineSeqNum)
        return false;
    if (packets && packets->owner && !packets->killed) {
        const auto &next = packets->owner;
        return next->id.streamSeqNum == inst->id.streamSeqNum &&
               next->pc == inst->pc->instAddr() + inst->staticInst->size();
    }
    if (transfers.empty())
        return false;
    auto next = transfers.front();
    // The critical word can arrive before the rest of its block.
    // Waiting for another word in that block is not a second refill.
    const Addr last = inst->pc->instAddr() + inst->staticInst->size() - 1;
    return next->pc / cpu.cacheLineSize() != last / cpu.cacheLineSize() &&
           next->state == FetchRequest::RequestIssuing &&
           !next->isDiscardable() &&
           next->id.streamSeqNum == inst->id.streamSeqNum &&
           next->pc == last + 1;
}

void
Fetch1::processResponse(Fetch1::FetchRequestPtr response,
    ForwardLineData &line)
{
    Fetch1ThreadInfo &thread = fetchInfo[response->id.threadId];
    PacketPtr packet = response->packet;

    /* Pass the prefetch abort (if any) on to Fetch2 in a ForwardLineData
     * structure */
    line.setFault(response->fault);
    /* Make sequence numbers valid in return */
    line.id = response->id;
    if (rocketFetch && response->fault == NoFault &&
        cpu.curCycle() > response->sent + Cycles(1))
        restartedLine = line.id.lineSeqNum;
    /* Set the PC in case there was a sequence change */
    set(line.pc, thread.pc);
    /* Set fetch address to virtual address */
    line.fetchAddr = response->pc;
    /* Set the lineBase, which is a sizeof(MachInst) aligned address <=
     *  pc.instAddr() */
    line.lineBaseAddr = response->request->getVaddr();

    if (response->fault != NoFault) {
        /* Stop fetching if there was a fault */
        /* Should probably try to flush the queues as well, but we
         * can't be sure that this fault will actually reach Execute, and we
         * can't (currently) selectively remove this stream from the queues */
        DPRINTF(Fetch, "Stopping line fetch because of fault: %s\n",
            response->fault->name());
        thread.state = Fetch1::FetchWaitingForPC;
    } else {
        line.adoptPacketData(packet);
        /* Null the response's packet to prevent the response from trying to
         *  deallocate the packet */
        response->packet = NULL;
    }
}

void
Fetch1::evaluate(const BranchData &mem, bool olderInID)
{
    const BranchData &execute_branch =
        mem.isBubble() ? *inp.outputWire : mem;
    const BranchData &fetch2_branch = *prediction.outputWire;
    ForwardLineData &line_out = *out.inputWire;

    assert(line_out.isBubble());

    for (ThreadID tid = 0; tid < cpu.numThreads; tid++)
        fetchInfo[tid].blocked = !nextStageReserve[tid].canReserve();

    /** Are both branches from later stages valid and for the same thread? */
    if (execute_branch.threadId != InvalidThreadID &&
        execute_branch.threadId == fetch2_branch.threadId) {

        Fetch1ThreadInfo &thread = fetchInfo[execute_branch.threadId];

        /* Are we changing stream?  Look to the Execute branches first, then
         * to predicted changes of stream from Fetch2 */
        if (execute_branch.isStreamChange()) {
            if (thread.state == FetchHalted) {
                DPRINTF(Fetch, "Halted, ignoring branch: %s\n", execute_branch);
            } else {
                changeStream(execute_branch);
            }

            if (!fetch2_branch.isBubble()) {
                DPRINTF(Fetch, "Ignoring simultaneous prediction: %s\n",
                    fetch2_branch);
            }

            /* The streamSeqNum tagging in request/response ->req should handle
             *  discarding those requests when we get to them. */
        } else if (thread.state != FetchHalted && fetch2_branch.isStreamChange()) {
            /* Handle branch predictions by changing the instruction source
             * if we're still processing the same stream (as set by streamSeqNum)
             * as the one of the prediction.
             */
            if (fetch2_branch.newStreamSeqNum != thread.streamSeqNum) {
                DPRINTF(Fetch, "Not changing stream on prediction: %s,"
                    " streamSeqNum mismatch\n",
                    fetch2_branch);
            } else {
                changeStream(fetch2_branch);
            }
        }
    } else {
        /* Fetch2 and Execute branches are for different threads */
        if (execute_branch.threadId != InvalidThreadID &&
            execute_branch.isStreamChange()) {

            if (fetchInfo[execute_branch.threadId].state == FetchHalted) {
                DPRINTF(Fetch, "Halted, ignoring branch: %s\n", execute_branch);
            } else {
                changeStream(execute_branch);
            }
        }

        if (fetch2_branch.threadId != InvalidThreadID &&
            fetch2_branch.isStreamChange()) {

            if (fetchInfo[fetch2_branch.threadId].state == FetchHalted) {
                DPRINTF(Fetch, "Halted, ignoring branch: %s\n", fetch2_branch);
            } else if (fetch2_branch.newStreamSeqNum != fetchInfo[fetch2_branch.threadId].streamSeqNum) {
                DPRINTF(Fetch, "Not changing stream on prediction: %s,"
                    " streamSeqNum mismatch\n", fetch2_branch);
            } else {
                changeStream(fetch2_branch);
            }
        }
    }

    if (mem.isBubble() && execute_branch.isStreamChange())
        nonSpecPackets = 2;
    if (packets)
        advancePackets(olderInID);

    // Frontend.scala:102-125: consecutive fetch packets can overlap.
    // A redirect into the final packet leaves no further packet in
    // this line. Recycle its completed slot before selecting the next
    // lookup, without adding another whole-line request or MSHR.
    if (rocketFetch && !transfers.empty()) {
        auto head = transfers.front();
        if (head->isComplete() && head->isDiscardable() &&
            maxLineWidth == 4 && (mem.isStreamChange() ||
            (fetch2_branch.isStreamChange() && !execute_branch.isStreamChange() &&
             fetch2_branch.threadId == head->id.threadId))) {
            // S2 killed S1's sequential packet. The corrected request
            // can use this slot now; an outstanding refill is not free.
            const auto tid = head->id.threadId;
            if (mem.isStreamChange() && mem.threadId == tid &&
                head->fault == NoFault)
                fetch2.killedPacket(mem, head->request->getVaddr());
            nextStageReserve[tid].freeReservation();
            popAndDiscard(transfers);
            fetchInfo[tid].blocked = !nextStageReserve[tid].canReserve();
        } else if (head->isComplete() && !head->isDiscardable() &&
            head->fault == NoFault &&
            head->pc + 4 >= head->request->getVaddr() +
                head->request->getSize()) {
            processResponse(head, line_out);
            popAndDiscard(transfers);
            if (const auto *target = fetch2.predictPacket(line_out)) {
                auto &thread = fetchInfo[line_out.id.threadId];
                set(thread.pc, *target);
                thread.fetchAddr = target->instAddr();
                nonSpecPackets = 0;
            }
        }
    }

    if (numInFlightFetches() < fetchLimit) {
        ThreadID fetch_tid = getScheduledThread();

        if (fetch_tid != InvalidThreadID) {
            DPRINTF(Fetch, "Fetching from thread %d\n", fetch_tid);

            /* Generate fetch to selected thread */
            fetchLine(fetch_tid);
            /* Take up a slot in the fetch queue */
            nextStageReserve[fetch_tid].reserve();
        } else {
            DPRINTF(Fetch, "No active threads available to fetch from\n");
        }
    }


    /* Halting shouldn't prevent fetches in flight from being processed */
    /* Step fetches through the icachePort queues and memory system */
    stepQueues();

    /* As we've thrown away early lines, if there is a line, it must
     *  be from the right stream */
    if (line_out.isBubble() && !transfers.empty() &&
        transfers.front()->isComplete())
    {
        Fetch1::FetchRequestPtr response = transfers.front();

        if (response->isDiscardable()) {
            nextStageReserve[response->id.threadId].freeReservation();

            DPRINTF(Fetch, "Discarding translated fetch as it's for"
                " an old stream\n");

            /* Wake up next cycle just in case there was some other
             *  action to do */
            cpu.wakeupOnEvent(Pipeline::Fetch1StageId);
        } else {
            DPRINTF(Fetch, "Processing fetched line: %s\n",
                response->id);

            processResponse(response, line_out);
        }

        popAndDiscard(transfers);
    }

    /* If we generated output, and mark the stage as being active
     *  to encourage that output on to the next stage */
    if (!line_out.isBubble())
        cpu.activityRecorder->activity();

    /* Fetch1 has no inputBuffer so the only activity we can have is to
     *  generate a line output (tested just above) or to initiate a memory
     *  fetch which will signal activity when it returns/needs stepping
     *  between queues */


    /* This looks hackish.  And it is, but there doesn't seem to be a better
     * way to do this.  The signal from commit to suspend fetch takes 1
     * clock cycle to propagate to fetch.  However, a legitimate wakeup
     * may occur between cycles from the memory system.  Thus wakeup guard
     * prevents us from suspending in that case. */

    for (auto& thread : fetchInfo) {
        thread.wakeupGuard = false;
    }
}

void
Fetch1::wakeupFetch(ThreadID tid)
{
    ThreadContext *thread_ctx = cpu.getContext(tid);
    Fetch1ThreadInfo &thread = fetchInfo[tid];
    set(thread.pc, thread_ctx->pcState());
    thread.fetchAddr = thread.pc->instAddr();
    nonSpecPackets = 2;
    thread.state = FetchRunning;
    thread.wakeupGuard = true;
    DPRINTF(Fetch, "[tid:%d]: Changing stream wakeup %s\n", tid, *thread.pc);

    cpu.wakeupOnEvent(Pipeline::Fetch1StageId);
}

bool
Fetch1::isDrained()
{
    bool drained = (!packets || (!packets->owner && !packets->s1 &&
                    !packets->s2 && !packets->replay)) &&
                   !discardedRefill && numInFlightFetches() == 0 &&
                   (*out.inputWire).isBubble();
    for (ThreadID tid = 0; tid < cpu.numThreads; tid++) {
        Fetch1ThreadInfo &thread = fetchInfo[tid];
        DPRINTF(Drain, "isDrained[tid:%d]: %s %s%s\n",
                tid,
                thread.state == FetchHalted,
                (numInFlightFetches() == 0 ? "" : "inFlightFetches "),
                ((*out.inputWire).isBubble() ? "" : "outputtingLine"));

        drained = drained && (thread.state != FetchRunning);
    }

    return drained;
}

void
Fetch1::FetchRequest::reportData(std::ostream &os) const
{
    os << id;
}

bool Fetch1::FetchRequest::isDiscardable() const
{
    Fetch1ThreadInfo &thread = fetch.fetchInfo[id.threadId];

    /* Can't discard lines in TLB/memory */
    return state != InTranslation && state != RequestIssuing &&
        (id.streamSeqNum != thread.streamSeqNum ||
        id.predictionSeqNum != thread.predictionSeqNum);
}

void
Fetch1::minorTrace() const
{
    // TODO: Un-bork minorTrace for THREADS
    // bork bork bork
    const Fetch1ThreadInfo &thread = fetchInfo[0];

    std::ostringstream data;

    if (thread.blocked)
        data << 'B';
    else
        (*out.inputWire).reportData(data);

    minor::minorTrace("state=%s icacheState=%s in_tlb_mem=%s/%s"
        " streamSeqNum=%d lines=%s\n", thread.state, icacheState,
        numFetchesInITLB, numFetchesInMemorySystem,
        thread.streamSeqNum, data.str());
    requests.minorTrace();
    transfers.minorTrace();
}

} // namespace minor
} // namespace gem5
