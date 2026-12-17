# ENGR 1050 final project template

A three-page project website you can copy, fill in, and publish for free with GitHub Pages. The pages match the [final project rubric](https://natrask.github.io/engr1050-fall2026/NewMaterial/FinalProject/rubric.html):

| Page | File | What goes on it |
|---|---|---|
| 1. Overview | `index.html` | Two bullets: your goal and what you achieved |
| 2. Components | `components.html` | Each component: what it is, plus photos or video of it working |
| 3. Final demo | `demo.html` | What the final demo should do, plus video of it doing it |

**See the example:** <https://natrask.github.io/engr1050-project-template/>

The example is "Team Hover", built from the helicopter labs in class. Replace its content with yours.

## Make your own copy (about 5 minutes)

One person in your group does this.

1. At the top of this page, click **Use this template** → **Create a new repository**.
2. **Owner:** your own GitHub username. **Repository name:** something short with no spaces, like `engr1050-final-project`. Choose **Public**, then click **Create repository**.
3. In your new repository, go to **Settings** → **Pages**. Under **Build and deployment**, set **Source** to **Deploy from a branch**, set **Branch** to `main` and `/ (root)`, and click **Save**.
4. Wait a minute or two, then refresh the Pages settings. A box appears saying **Your site is live at** followed by your address, for example `https://yourname.github.io/engr1050-final-project/`.
5. Go to **Settings** → **Collaborators** → **Add people** and add your teammates so they can edit too.

## How to edit

Each page is a short HTML file. Open one on GitHub and click the pencil icon to edit it in your browser. Copy the pattern you need:

- **Text:** `<h2>` for a heading, `<p>` for a paragraph, `<ul>` and `<li>` for bullets.
- **Photo:** upload it to `media/`, then add `<img src="media/yourphoto.jpg" alt="what the photo shows" width="400">`.
- **Video:** upload an `.mp4` to `media/`, then add `<video src="media/yourvideo.mp4" controls width="560"></video>`. The browser upload takes files up to 25 MB, about a minute of phone video. For a longer video, upload it to YouTube as **Unlisted**, click **Share** → **Embed**, and paste that code into the page.

`style.css` sets the font and the page width.

Want help from an AI model? Read the course guide [Using an LLM to adapt your project website](https://natrask.github.io/engr1050-fall2026/NewMaterial/FinalProject/llm_guide.html).

## Before you publish

- **Your site is public.** Anyone on the internet can see it. If you'd like to stay anonymous, list your group name only, like the example does, and check your photos and videos for faces, names, and screens with personal information.
- Open every page on a phone and on a laptop. Check that every photo loads, every video plays, and every link works.
- Delete the example photos and video you aren't using from `media/`.
- Submit the link to your **live site** (the `github.io` address), not the repository.

## Credits

Example photos: ENGR 1050, University of Pennsylvania.
