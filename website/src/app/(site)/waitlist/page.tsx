import { ContentPage } from "@/components/pages/ContentPage";
import { getPage, pageMetadata } from "@/components/pages/content";
import { WaitlistForm } from "@/components/pages/WaitlistForm";
import { JsonLd } from "@/components/seo/JsonLd";
import { gitLastModified } from "@/components/seo/lastmod";
import { breadcrumbs, webPage } from "@/components/seo/schemas";
import { mainLoc } from "@/components/seo/urls";
import { siteConfig } from "@/lib/site";

export const generateMetadata = () => pageMetadata("waitlist");

export default async function WaitlistPage() {
  const { title, description } = (await getPage("waitlist")).frontmatter;
  return (
    <ContentPage slug="waitlist" heroExtra={<WaitlistForm />}>
      <JsonLd
        data={[
          webPage({ name: title, description, url: mainLoc("/waitlist"), dateModified: gitLastModified("content/pages/waitlist.mdx") }),
          breadcrumbs([
            { name: siteConfig.name, url: mainLoc("/") },
            { name: title, url: mainLoc("/waitlist") },
          ]),
        ]}
      />
    </ContentPage>
  );
}
