// GRALP 离散策略 v1 的类型定义与元数据（对应 exported/gralp_discrete_v1）

export interface GralpLayerJson {
  type: string;
  in: number;
  out: number;
  W: number[][];
  b: number[];
}

export interface GralpPolicyJson {
  model_version: string;
  arch: string;
  feature_version: string;
  input_dim: number;
  output_dim: number;
  activation: string;
  output_activation: string;
  class_order: string[];
  action_commands: string[];
  layers: GralpLayerJson[];
}

export interface GralpMetaJson {
  model_version: string;
  feature_version: string;
  input_dim: number;
  action_names: string[];
  action_commands: string[];
  ray_max_cm: number;
  goal_dist_max_cm: number;
  confidence_threshold: number;
  weights_sha256: string;
  weights_fingerprint: number;
}

export class PolicyResult {
  probs: number[] = [0, 0, 0, 0];
  topClass: number = 3;
  topProb: number = 0;
  cmd: string = '4';
  latencyMs: number = 0;
}
