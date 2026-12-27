// GRALP 离散策略 v1：纯 ArkTS 推理（35 -> 128 -> 128 -> 4，softmax）
// 模型文件: resources/rawfile/models/gralp_discrete_v1/{policy_v1.json, meta.json}
// 校验: feature_version 必须为 obs35-v1；weights_fingerprint(FNV-1a 32bit) 必须一致
import { GralpLayerJson, GralpMetaJson, GralpPolicyJson, PolicyResult } from './PolicyTypes';

export class GralpDiscretePolicy {
  private layers: GralpLayerJson[] = [];
  private meta: GralpMetaJson | null = null;
  private loaded: boolean = false;
  private loadError: string = '';

  public isLoaded(): boolean {
    return this.loaded;
  }

  public getLoadError(): string {
    return this.loadError;
  }

  public getMeta(): GralpMetaJson | null {
    return this.meta;
  }

  public static fnv1a(layers: GralpLayerJson[]): number {
    let acc: number = 2166136261;
    for (let li = 0; li < layers.length; li++) {
      const W = layers[li].W;
      const b = layers[li].b;
      for (let o = 0; o < W.length; o++) {
        const row = W[o];
        for (let i = 0; i < row.length; i++) {
          const iv = (Math.round(row[i] * 1e5) >>> 0);
          acc = Math.imul(((acc ^ iv) >>> 0), 16777619) >>> 0;
        }
      }
      for (let o = 0; o < b.length; o++) {
        const iv = (Math.round(b[o] * 1e5) >>> 0);
        acc = Math.imul(((acc ^ iv) >>> 0), 16777619) >>> 0;
      }
    }
    return acc >>> 0;
  }

  /** 从 rawfile 文本加载并校验；成功返回空串，失败返回原因 */
  public loadFromText(policyText: string, metaText: string): string {
    this.loaded = false;
    this.loadError = '';
    try {
      const meta = JSON.parse(metaText) as GralpMetaJson;
      const policy = JSON.parse(policyText) as GralpPolicyJson;
      if (policy.feature_version !== 'obs35-v1' || meta.feature_version !== 'obs35-v1') {
        this.loadError = '特征版本不匹配 (need obs35-v1)';
        return this.loadError;
      }
      if (policy.input_dim !== 35 || policy.layers.length !== 3) {
        this.loadError = '模型结构不匹配';
        return this.loadError;
      }
      if (policy.output_dim !== 4 || policy.action_commands.join(',') !== '0,2,3,4') {
        this.loadError = '动作映射不匹配';
        return this.loadError;
      }
      // 形状检查
      let inDim = 35;
      for (let li = 0; li < 3; li++) {
        const l = policy.layers[li];
        if (l.in !== inDim || l.W.length !== l.out || l.b.length !== l.out) {
          this.loadError = '层形状不匹配 L' + li;
          return this.loadError;
        }
        for (let o = 0; o < l.W.length; o++) {
          if (l.W[o].length !== l.in) {
            this.loadError = '层权重形状不匹配 L' + li;
            return this.loadError;
          }
        }
        inDim = l.out;
      }
      const fp = GralpDiscretePolicy.fnv1a(policy.layers);
      if (fp !== (meta.weights_fingerprint >>> 0)) {
        this.loadError = '权重指纹不匹配';
        return this.loadError;
      }
      this.layers = policy.layers;
      this.meta = meta;
      this.loaded = true;
      return '';
    } catch (e) {
      this.loadError = '模型解析失败';
      return this.loadError;
    }
  }

  /** 推理：obs 35 维 -> 4 类概率；latencyMs 由调用方计时填入 */
  public infer(obs: number[], latencyMs: number): PolicyResult {
    const res = new PolicyResult();
    res.latencyMs = latencyMs;
    if (!this.loaded) {
      res.cmd = '4';
      return res;
    }
    let x: number[] = obs;
    for (let li = 0; li < this.layers.length; li++) {
      const l = this.layers[li];
      const y: number[] = [];
      for (let o = 0; o < l.out; o++) {
        let s = l.b[o];
        const w = l.W[o];
        for (let i = 0; i < l.in; i++) {
          s += w[i] * x[i];
        }
        if (li < this.layers.length - 1 && s < 0) {
          s = 0;
        }
        y.push(s);
      }
      x = y;
    }
    // softmax
    let mx = x[0];
    for (let i = 1; i < x.length; i++) {
      if (x[i] > mx) {
        mx = x[i];
      }
    }
    let sum = 0;
    const ex: number[] = [];
    for (let i = 0; i < x.length; i++) {
      const v = Math.exp(x[i] - mx);
      ex.push(v);
      sum += v;
    }
    let top = 0;
    let topProb = -1;
    for (let i = 0; i < ex.length; i++) {
      res.probs[i] = ex[i] / sum;
      if (res.probs[i] > topProb) {
        topProb = res.probs[i];
        top = i;
      }
    }
    res.topClass = top;
    res.topProb = topProb;
    const cmds: string[] = ['0', '2', '3', '4'];
    res.cmd = cmds[top];
    return res;
  }
}
