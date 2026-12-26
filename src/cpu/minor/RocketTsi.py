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
    caches = VectorParam.RocketDCache([], "Rocket data caches on this bus")


class RocketTsiRP(RandomRP):
    type = "RocketTsiRP"
    cxx_class = "gem5::minor::RocketTsiRP"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    instruction = Param.Bool(False, "Use the I-cache refill selector")
    boot_rom = Param.Bool(False, "The hart fetches the waiting ROM line itself")


class RocketTsiCache(Cache):
    type = "RocketTsiCache"
    cxx_class = "gem5::minor::RocketTsiCache"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    tsi_image = Param.String("Paired RTL ELF describing the host writes")
    boot_rom = Param.Bool(False, "Wait for ROM WFI and post MSIP after loading")
    replacement_policy = RocketTsiRP()
