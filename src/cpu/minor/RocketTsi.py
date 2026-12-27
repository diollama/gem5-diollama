"""Rocket coherence domain and optional single-hart TSI initialization."""

from m5.objects.Cache import Cache
from m5.objects.ReplacementPolicies import RandomRP
from m5.objects.XBar import L2XBar
from m5.params import Param, RequestPort, VectorParam
from m5.SimObject import PyBindMethod


class RocketProbeDomain(L2XBar):
    """Hold conflicting probes while a Rocket data cache owns a grant."""

    type = "RocketProbeDomain"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    cxx_class = "gem5::minor::RocketProbeDomain"
    cxx_exports = [PyBindMethod("restart")]
    caches = VectorParam.RocketDCache([], "Rocket data caches on this bus")


class RocketTsiRP(RandomRP):
    """Rocket I-cache or inclusive directory selector, with or without TSI."""

    type = "RocketTsiRP"
    cxx_class = "gem5::minor::RocketTsiRP"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    cxx_exports = [PyBindMethod("restart")]
    instruction = Param.Bool(False, "Use the I-cache refill selector")
    initial_state = Param.UInt16(1, "Initial nonzero replacement LFSR")


class RocketL2Cache(Cache):
    type = "RocketL2Cache"
    cxx_class = "gem5::minor::RocketL2Cache"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    cxx_exports = [PyBindMethod("hold")]
    clean_copies = Param.Bool(False, "Keep L2 dirty ownership on shared reads")


class RocketTsiCache(RocketL2Cache):
    """Shared Rocket L2. Host loading and polling are optional."""

    type = "RocketTsiCache"
    cxx_class = "gem5::minor::RocketTsiCache"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    cxx_exports = [PyBindMethod("htifCommand"), PyBindMethod("resumeHtif")]
    poll_port = RequestPort("Coherent TSI Get path on the shared L2 bus")
    tohost = Param.Addr(0, "HTIF mailbox from the loaded ELF, zero disables polling")
    tsi_image = Param.String("", "Paired RTL ELF; empty disables host loading")
    boot_rom = Param.Bool(False, "Wait for ROM WFI and post MSIP after loading")
    replacement_policy = RocketTsiRP()
