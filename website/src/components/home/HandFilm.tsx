"use client";

import { useEffect, useRef } from "react";
import { useStoryMotion } from "@/lib/scroll/motion";

type Props = { src: string; poster: string; alt: string };

/**
 * Silent, looping film across the whole page. Plays while in view; a click or tap pauses it.
 * With reduced motion it is a still picture until "Play animation" (MotionToggle) or a click.
 */
export function HandFilm({ src, poster, alt }: Props) {
  const ref = useRef<HTMLVideoElement>(null);
  const stopped = useRef(false);
  const motion = useStoryMotion();

  useEffect(() => {
    const video = ref.current;
    if (!video) return;
    const io = new IntersectionObserver(
      ([e]) => {
        if (!e.isIntersecting) video.pause();
        else if (motion && !stopped.current) video.play().catch(() => {});
      },
      { threshold: 0.25 },
    );
    io.observe(video);
    return () => {
      io.disconnect();
      video.pause();
    };
  }, [motion]);

  const toggle = () => {
    const video = ref.current;
    if (!video) return;
    stopped.current = !video.paused;
    if (video.paused) video.play().catch(() => {});
    else video.pause();
  };

  return <video ref={ref} className="home-hand__film" src={src} poster={poster} aria-label={alt} width={1600} height={900} muted loop playsInline preload="none" onClick={toggle} />;
}
