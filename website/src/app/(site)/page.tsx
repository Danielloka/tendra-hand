import type { Metadata } from "next";
import { ClosingCta } from "@/components/home/ClosingCta";
import { home } from "@/components/home/content";
import { ElectronicsDiagram } from "@/components/home/ElectronicsDiagram";
import { HandToday } from "@/components/home/HandToday";
import { Hero } from "@/components/home/Hero";
import { HomeRoadmap } from "@/components/home/HomeRoadmap";
import { ScrollStory } from "@/components/home/ScrollStory";
import { Stats } from "@/components/home/Stats";
import { StorySection } from "@/components/home/StorySection";
import { JsonLd } from "@/components/seo/JsonLd";
import { WaitlistCallout } from "@/components/ui/WaitlistCallout";
import { sourceCodeSchema } from "@/components/seo/schemas";
import { HOME_DESCRIPTION, HOME_TITLE, socialMeta } from "@/components/seo/social";
import "@/components/home/home.css";

export const metadata: Metadata = socialMeta({ title: HOME_TITLE, description: HOME_DESCRIPTION, url: "/", absoluteTitle: true });

/*
 * Homepage: hero → scroll story (sticky 3D hand + five chapters) → the hand today → stats →
 * roadmap → closing CTA. The waitlist card opens the story, right under the hero. All text is server-rendered from content/home.json;
 * the client parts (ScrollStory, HandStage) only add motion and the canvas.
 */
export default function Home() {
  const chapters = home.story.map((s) => ({ id: s.id, label: s.kicker }));
  return (
    <>
      <JsonLd data={sourceCodeSchema()} />
      <ScrollStory hero={<Hero />} chapters={chapters}>
        {/* First thing after the hero: the waitlist card (not a story chapter, so no data-story-section). */}
        <section className="story-waitlist" aria-label="Waitlist">
          <div className="container">
            <WaitlistCallout className="story-waitlist__card" />
          </div>
        </section>
        {home.story.map((section) => (
          <StorySection key={section.id} section={section}>
            {section.id === "electronics" && <ElectronicsDiagram diagram={home.diagram} />}
          </StorySection>
        ))}
      </ScrollStory>
      <HandToday />
      <Stats />
      <HomeRoadmap />
      <ClosingCta />
    </>
  );
}
