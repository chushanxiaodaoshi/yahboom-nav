"""Write a trinary map copy with tiny isolated occupied components removed."""

import argparse
from pathlib import Path

import cv2
import numpy as np
from scipy import ndimage
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    metadata = yaml.safe_load(args.source.read_text())
    if metadata.get('mode', 'trinary') != 'trinary' or metadata['negate']:
        parser.error('expected a non-negated trinary map')
    image = cv2.imread(str(args.source.parent / metadata['image']), cv2.IMREAD_GRAYSCALE)
    if image is None:
        parser.error('cannot read map image')
    occupancy = (255.0 - image) / 255.0
    free = occupancy < metadata['free_thresh']
    # 用八邻域连通域统计面积。按地图分辨率把 0.01 m² 换算成格数，避免写死像素阈值。
    labels, _ = ndimage.label(occupancy > metadata['occupied_thresh'], np.ones((3, 3)))
    sizes = np.bincount(labels.ravel())
    for i in np.flatnonzero((sizes > 0) & (sizes <= round(0.01 / metadata['resolution'] ** 2))):
        if i == 0:
            continue
        component = labels == i
        # 只有周围两格都确认可通行时才去掉小点，保留紧邻墙体或未知区域的回波。
        ring = ndimage.binary_dilation(component, structure=np.ones((5, 5))) & ~component
        if ring.any() and free[ring].all():
            image[component] = 254
    destination_image = args.destination.with_suffix('.pgm')
    if (args.destination.resolve() == args.source.resolve() or
            destination_image.resolve() == (args.source.parent / metadata['image']).resolve()):
        parser.error('destination must differ from the original map')
    if not cv2.imwrite(str(destination_image), image):
        parser.error('cannot write destination image')
    metadata['image'] = destination_image.name
    args.destination.write_text(yaml.safe_dump(metadata, sort_keys=False))


if __name__ == '__main__':
    main()
