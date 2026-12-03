/**
 * Domain: X-Band AESA Phased-Array Radar Space-Time Adaptive Processing (STAP), Ch
 * Module: frontend/isar_turntable_rcs_use_breaker_command_hook_17
 * Standard: IEEE-STD-149-1720-STANAG-4607-2026
 * Governing Law: NearFieldToFarFieldHankel (coeff=3.8400e+01)
 */

export type InverseSarRangeProfileOperationalRegime =
  | "COLD_STANDBY"
  | "PRE_START_CHECK"
  | "CLOSED_LOOP_NOMINAL"
  | "HIGH_GRADIENT_DAMPING"
  | "DEGRADED_FALLBACK"
  | "INTERLOCK_SCRAM_LATCHED";

export interface InverseSarRangeProfilePacket {
  readonly packetId: string;
  readonly facilityNodeId: string;
  readonly epochMs: number;
  readonly monostatic_rcs_dbsm: number;
  readonly cross_pol_isolation_db: number;
  readonly quadratic_phase_err_rad: number;
  readonly active_vswr_ratio: number;
  readonly harmonicDistortion: number;
  readonly ambientStressFactor: number;
  readonly redundantChannelHealthy: boolean;
}

export interface InverseSarRangeProfileEval {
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
  readonly activeRegime: InverseSarRangeProfileOperationalRegime;
  readonly interlockTripped: boolean;
}

export const NOMINAL_SETPOINT_A_17: number = -18.500000;
export const NOMINAL_TOLERANCE_A_17: number = 0.300000;
export const NOMINAL_SETPOINT_B_17: number = 0.180000;
export const PRIMARY_LAW_COEFF_17: number = 3.84000000e+01;
export const SECONDARY_LAW_COEFF_17: number = 4.25000000e+01;

export class InverseSarRangeProfileDeterministicSimulatorM17S1 {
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
  private activeRegime: InverseSarRangeProfileOperationalRegime = "COLD_STANDBY";

  constructor(nodeId: string, dtSec: number = 0.005) {
    this.nodeId = nodeId;
    this.dtSec = Math.max(dtSec, 1e-5);
    this.setpoint = -18.500000;
    this.tolerance = 0.300000;
    this.stateX = [-18.500000, 0.0, -2.775000, 1.0];
    this.covDiag = [0.300000, 0.150000, 0.240000, 0.01];
  }

  public validatePacket(pkt: InverseSarRangeProfilePacket): boolean {
    if (pkt.epochMs <= 0) return false;
    if (!Number.isFinite(pkt.monostatic_rcs_dbsm)) return false;
    if (!Number.isFinite(pkt.cross_pol_isolation_db)) return false;
    if (!Number.isFinite(pkt.quadratic_phase_err_rad)) return false;
    if (!Number.isFinite(pkt.active_vswr_ratio)) return false;
    if (pkt.harmonicDistortion < 0 || pkt.harmonicDistortion > 1) return false;
    return pkt.ambientStressFactor > 0;
  }

  public stepFilter(pkt: InverseSarRangeProfilePacket): InverseSarRangeProfileEval {
    this.processedFrames += 1;
    if (!this.validatePacket(pkt)) {
      this.consecutiveFaults += 1;
      this.activeRegime = "DEGRADED_FALLBACK";
      return {
        nodeId: this.nodeId,
        epochMs: pkt.epochMs,
        posteriorEstimate: this.stateX[0],
        posteriorVelocity: this.stateX[1],
        innovationResidual: 0,
        kalmanGain: 0,
        mahalanobisDistance: 99.9,
        helmholtzEnergy: 0,
        controlActuationEffort: 0,
        allanVariance: this.computeAllanVariance(),
        activeRegime: this.activeRegime,
        interlockTripped: true,
      };
    }
    const predX0 = this.stateX[0] + this.dtSec * this.stateX[1];
    const predX1 = 0.95 * this.stateX[1] - 0.14 * (this.stateX[0] - this.setpoint);
    const predX2 = 0.88 * this.stateX[2] + 0.12 * pkt.quadratic_phase_err_rad;
    const dampX3 = this.stateX[3] * (1 - 0.01 * pkt.harmonicDistortion);
