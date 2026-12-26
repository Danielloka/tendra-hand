import Link from "@/components/ui/Link";
import { Reveal } from "@/components/ui/Reveal";
import { SectionHead } from "@/components/ui/SectionHead";
import { home } from "./content";
import { HandFilm } from "./HandFilm";

/** The current version of the hand: a rendered film and its numbers (content/home.json `hand`). */
export function HandToday() {
  const { kicker, title, lead, video, specs, note, link } = home.hand;
  return (
    <section className="section home-hand">
      <div className="container">
        <SectionHead kicker={kicker} title={title} lead={lead} />
      </div>
      <HandFilm {...video} />
      <div className="container">
        <dl className="home-hand__specs">
          {specs.map((s, i) => (
            <Reveal key={s.label} className="stat home-hand__spec" delay={(i % 4) * 60}>
              <dt className="stat__label">{s.label}</dt>
              <dd className="stat__value">
                {s.value}
                {s.unit && <span className="stat__unit">{s.unit}</span>}
              </dd>
            </Reveal>
          ))}
        </dl>
        <p className="caption home-hand__note">
          {note} <Link href={link.href}>{link.label}</Link>
        </p>
      </div>
    </section>
  );
}
