import { useRef } from 'react';

interface SplitHandleProps {
  /** 'col' = vertical bar dragging left/right; 'row' = horizontal bar dragging up/down */
  direction: 'col' | 'row';
  onDrag: (deltaPx: number) => void;
  onDoubleClick?: () => void;
  title?: string;
}

/**
 * Pointer-captured drag splitter that works smoothly even when dragging over
 * Leaflet maps, SVGs, or MJPEG video streams.
 */
export function SplitHandle({
  direction,
  onDrag,
  onDoubleClick,
  title = 'Drag to resize (double-click to reset)',
}: SplitHandleProps) {
  const lastPosRef = useRef<number | null>(null);
  const draggingRef = useRef(false);

  const handlePointerDown = (e: React.PointerEvent<HTMLDivElement>) => {
    e.preventDefault();
    draggingRef.current = true;
    lastPosRef.current = direction === 'col' ? e.clientX : e.clientY;
    e.currentTarget.setPointerCapture(e.pointerId);
    document.body.style.cursor = direction === 'col' ? 'col-resize' : 'row-resize';
  };

  const handlePointerMove = (e: React.PointerEvent<HTMLDivElement>) => {
    if (!draggingRef.current || lastPosRef.current === null) return;
    const cur = direction === 'col' ? e.clientX : e.clientY;
    const delta = cur - lastPosRef.current;
    if (delta !== 0) {
      lastPosRef.current = cur;
      onDrag(delta);
    }
  };

  const handlePointerUp = (e: React.PointerEvent<HTMLDivElement>) => {
    if (!draggingRef.current) return;
    draggingRef.current = false;
    lastPosRef.current = null;
    try {
      e.currentTarget.releasePointerCapture(e.pointerId);
    } catch {
      // Ignore if already released
    }
    document.body.style.cursor = '';
  };

  if (direction === 'col') {
    return (
      <div
        role="separator"
        aria-orientation="vertical"
        title={title}
        onPointerDown={handlePointerDown}
        onPointerMove={handlePointerMove}
        onPointerUp={handlePointerUp}
        onPointerCancel={handlePointerUp}
        onDoubleClick={onDoubleClick}
        className="w-2 -mx-0.5 shrink-0 cursor-col-resize group flex items-center justify-center relative z-20 select-none touch-none"
      >
        <div className="w-[2px] h-10 rounded-full bg-slate-700/70 group-hover:bg-sky-400 group-hover:h-16 group-active:bg-sky-300 transition-all" />
      </div>
    );
  }

  return (
    <div
      role="separator"
      aria-orientation="horizontal"
      title={title}
      onPointerDown={handlePointerDown}
      onPointerMove={handlePointerMove}
      onPointerUp={handlePointerUp}
      onPointerCancel={handlePointerUp}
      onDoubleClick={onDoubleClick}
      className="h-2 -my-0.5 shrink-0 cursor-row-resize group flex items-center justify-center relative z-20 select-none touch-none"
    >
      <div className="h-[2px] w-10 rounded-full bg-slate-700/70 group-hover:bg-sky-400 group-hover:w-16 group-active:bg-sky-300 transition-all" />
    </div>
  );
}
