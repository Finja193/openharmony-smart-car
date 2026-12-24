export const renderField: (
  vals: number[],
  has: number[],
  w: number,
  h: number,
  yaw: number,
  pitch: number
) => ArrayBuffer;

export const renderVolume: (
  topVals: number[],
  topHas: number[],
  botVals: number[],
  botHas: number[],
  w: number,
  h: number,
  yaw: number,
  pitch: number
) => ArrayBuffer;

export const renderMulti: (
  allVals: number[],
  allHas: number[],
  w: number,
  h: number,
  yaw: number,
  pitch: number,
  selected: number
) => ArrayBuffer;
