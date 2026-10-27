import React from 'react';
import GlbViewer from './GlbViewer';

type Props = {
  caption?: string;
  height?: number;
  eager?: boolean;
};

export default function RestockingCellViewer({
  caption = 'Restocking cell as in the showcase demo: robot on the rail reaching to the shelf, labelled products on the lanes, packed back room on the stock tray.',
  height,
  eager,
}: Props) {
  return <GlbViewer kind="combined" caption={caption} height={height} eager={eager} />;
}
