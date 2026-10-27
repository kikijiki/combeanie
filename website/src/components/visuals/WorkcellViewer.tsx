import React from 'react';
import GlbViewer from './GlbViewer';

type Props = {
  caption?: string;
  height?: number;
};

export default function WorkcellViewer({
  caption = 'Gravity-fed shelf with six lanes, stock tray, and overhead camera, stocked with the labelled products of the showcase demo.',
  height,
}: Props) {
  return <GlbViewer kind="workcell" caption={caption} height={height} />;
}
