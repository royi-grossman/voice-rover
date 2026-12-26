import type { CompressedImage } from '../ros/types';

export const decodeImage = ({ data, format }: CompressedImage): Promise<ImageBitmap> => {
  const bytes = Uint8Array.from(atob(data), (c) => c.charCodeAt(0));
  const type = format.includes('png') ? 'image/png' : 'image/jpeg';
  return createImageBitmap(new Blob([bytes], { type }));
};
