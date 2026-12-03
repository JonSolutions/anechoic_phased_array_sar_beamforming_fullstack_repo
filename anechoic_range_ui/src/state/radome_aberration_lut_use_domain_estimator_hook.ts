/**
 * Domain: X-Band AESA Phased-Array Radar Space-Time Adaptive Processing (STAP), Ch
 * Module: frontend/monopulse_sum_delta_use_domain_estimator_hook_16
 * Standard: IEEE-STD-149-1720-STANAG-4607-2026
 * Governing Law: MonostaticRadarRangeEquation (coeff=2.4800e+01)
 */

export type BaylissTaylorWeightingOperationalRegime =
  | "COLD_STANDBY"
  | "PRE_START_CHECK"
  | "CLOSED_LOOP_NOMINAL"
  | "HIGH_GRADIENT_DAMPING"
  | "DEGRADED_FALLBACK"
  | "INTERLOCK_SCRAM_LATCHED";

export interface BaylissTaylorWeightingPacket {
  readonly packetId: string;
  readonly facilityNodeId: string;
  readonly epochMs: number;
  readonly angle_off_boresight_mrad: number;
  readonly null_depth_db: number;
  readonly sfdr_spurious_free_db: number;
  readonly boresight_error_slope: number;
  readonly harmonicDistortion: number;
  readonly ambientStressFactor: number;
  readonly redundantChannelHealthy: boolean;
}

export interface BaylissTaylorWeightingEval {
  readonly nodeId: string;
  readonly epochMs: number;
  readonly posteriorEstimate: number;
  readonly posteriorVelocity: number;
  readonly innovationResidual: number;
  readonly kalmanGain: number;
  readonly mahalanobisDistance: number;
  readonly helmholtzEnergy: number;
  readonly controlActuationEffort: number;
  readonly allanVariance: number;
  readonly activeRegime: BaylissTaylorWeightingOperationalRegime;
  readonly interlockTripped: boolean;
}

export const NOMINAL_SETPOINT_A_16: number = -34.000000;
export const NOMINAL_TOLERANCE_A_16: number = 0.400000;
export const NOMINAL_SETPOINT_B_16: number = 78.500000;
export const PRIMARY_LAW_COEFF_16: number = 2.48000000e+01;
export const SECONDARY_LAW_COEFF_16: number = -1.32000000e+01;

export class BaylissTaylorWeightingDeterministicSimulatorM16S1 {
  private readonly nodeId: string;
  private readonly dtSec: number;
  private readonly setpoint: number;
  private readonly tolerance: number;
  private stateX: [number, number, number, number];
  private covDiag: [number, number, number, number];
  private readonly windowHistory: number[] = [];
  private readonly innovationHistory: number[] = [];
  private consecutiveFaults: number = 0;
  private processedFrames: number = 0;
  private activeRegime: BaylissTaylorWeightingOperationalRegime = "COLD_STANDBY";

  constructor(nodeId: string, dtSec: number = 0.005) {
    this.nodeId = nodeId;
    this.dtSec = Math.max(dtSec, 1e-5);
    this.setpoint = -34.000000;
    this.tolerance = 0.400000;
    this.stateX = [-34.000000, 0.0, -5.100000, 1.0];
    this.covDiag = [0.400000, 0.200000, 0.320000, 0.01];
  }

  public validatePacket(pkt: BaylissTaylorWeightingPacket): boolean {
    if (pkt.epochMs <= 0) return false;
    if (!Number.isFinite(pkt.angle_off_boresight_mrad)) return false;
    if (!Number.isFinite(pkt.null_depth_db)) return false;
    if (!Number.isFinite(pkt.sfdr_spurious_free_db)) return false;
    if (!Number.isFinite(pkt.boresight_error_slope)) return false;
    if (pkt.harmonicDistortion < 0 || pkt.harmonicDistortion > 1) return false;
    return pkt.ambientStressFactor > 0;
  }

  public stepFilter(pkt: BaylissTaylorWeightingPacket): BaylissTaylorWeightingEval {
    this.processedFrames += 1;
    if (!this.validatePacket(pkt)) {
      this.consecutiveFaults += 1;
      this.activeRegime = "DEGRADED_FALLBACK";
      return {
        nodeId: this.nodeId,
        epochMs: pkt.epochMs,
