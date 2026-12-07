# Git and GitHub, from nothing

Written for someone who has never used git. No prior knowledge assumed, and
nothing here is a ritual you follow without understanding — each command says
what it actually does.

If you only want this repo online and nothing else, do **Part 1** and stop.

---

## What git actually is

Git is a **history of your folder**. Not a backup, not a sync tool — a record
of every state the folder has been in, with a note saying what changed and why.

Three things to keep straight, because almost all beginner confusion is these
three being mixed up:

| | what it is | lives |
|---|---|---|
| **working directory** | the files as they are right now on disk | your laptop |
| **repository** | the saved history of those files | a hidden `.git/` folder, also on your laptop |
| **remote** | a copy of the repository somewhere else | GitHub |

Git is **local**. GitHub is a website that hosts a copy. You can use git with
no internet and no GitHub account at all; pushing to GitHub is a separate,
optional step. People conflate them constantly and then cannot work out why
something failed.

A **commit** is one saved state of the whole folder, with a message. Not a
file — the whole folder. Think of it as a numbered photograph of the project.

---

## Part 1 — get this repo onto your GitHub

### 1.1 Install git

Download from <https://git-scm.com/download/win>. Accept every default. The
one screen worth reading asks about the default branch name — pick **main**.

Open a new Command Prompt and check:

```
git --version
```

**Pass:** it prints a version. If it says "not recognized", the installer did
not add git to PATH — reopen the Command Prompt, and if it still fails,
reinstall and choose "Git from the command line and also from 3rd-party
software" on the PATH screen.

### 1.2 Tell git who you are

Every commit is stamped with a name and an email. This is not a login — it is
just text written into the history.

```
git config --global user.name "Divyamshu Nagesh"
git config --global user.email "you@example.com"
```

**This email becomes public** on every commit of every public repo you ever
push. Think about which address you want attached to that — a work address on
a personal project is a choice, not an accident to discover later.

GitHub can give you a no-reply address that keeps your real one private:
**GitHub → Settings → Emails → Keep my email addresses private**. It shows an
address like `12345678+username@users.noreply.github.com`. Use that one in the
command above if you would rather not publish a real inbox.

Check what you set:

```
git config --global --list
```

### 1.3 Turn the folder into a repository

```
cd "C:\Users\divyamshu.nagesh\Downloads\7Inch Drone\mavlink-guardrails"
# the LOCAL folder name does not have to match the GitHub repo name - git does not care
git init
```

`git init` creates the hidden `.git/` folder. Nothing else changes — your files
are untouched. The folder is now a repository with no commits in it.

### 1.4 See what git sees

```
git status
```

Everything will be listed as **untracked** — git knows the files exist but is
not yet recording them.

Notice what is *not* listed: `__pycache__/` and `*.pyc`. That is `.gitignore`
doing its job. Those are generated files; committing them is noise.

### 1.5 Stage and commit

Two steps, and the two-step thing is the part beginners find strange.

```
git add .
```

**Staging** picks which changes go into the next commit. `.` means everything
in this folder. The point of a separate staging step is that you can commit
*some* of your changes and not others — useful once you are making several
unrelated edits at once. For now, everything.

```
git commit -m "Companion-computer flight scripts with guards that prove they worked"
```

That writes the commit. `-m` is the message. Write messages that say **why**,
not what — `git` already knows which lines changed; it does not know your
reasoning.

Check it worked:

```
git log --oneline
```

One line, with a short hash like `a3f9c21`. That hash is the commit's name.

**At this point your work is saved in git, on your laptop, and GitHub is not
involved yet.** If you stopped here you would still have a history.

### 1.6 Make the GitHub repository

On <https://github.com> → **+** (top right) → **New repository**.

| field | value |
|---|---|
| Repository name | `7Inch-Indoor-Drone` |
| Description | Companion-computer flight scripts that refuse to lie about what happened |
| Public / Private | your call. Public means your commit email is searchable from the first push, and you cannot un-publish what has been indexed |
| Add a README | **No** |
| Add .gitignore | **No** |
| Add a licence | **No** |

Those last three matter. Tick any of them and GitHub creates a commit of its
own, your local history and GitHub's history will have no common ancestor, and
your first push will be rejected with a message about unrelated histories. Leave
the repo empty and this cannot happen.

### 1.7 Connect and push

GitHub shows you the commands after creating the repo. They are:

```
git remote add origin https://github.com/DivyamshuYN/7Inch-Indoor-Drone.git
git branch -M main
git push -u origin main
```

What each one does:

- `git remote add origin <url>` — saves that URL under the nickname `origin`.
  "origin" is just a convention for "the main remote"; nothing magic about it.
- `git branch -M main` — renames your branch to `main`. Older git defaults to
  `master`; GitHub expects `main`.
- `git push -u origin main` — uploads. `-u` remembers the pairing so that from
  now on plain `git push` is enough.

**Authentication:** a browser window opens, or you are asked for a username and
password. **Your GitHub password will not work** — GitHub stopped accepting it
for git in 2021. Use a Personal Access Token instead:

**GitHub → Settings → Developer settings → Personal access tokens → Tokens
(classic) → Generate new token**. Tick the `repo` scope. Copy the token — it is
shown **once**. Paste it where git asks for a password.

Reference: <https://docs.github.com/en/authentication/keeping-your-account-and-data-secure/managing-your-personal-access-tokens>

**Pass:** refresh the GitHub page and your files are there.

---

## Part 2 — working on it from here

### The loop you will use every time

```
git status            # what changed?
git diff              # show me the actual changes
git add .             # stage them
git commit -m "..."   # save them locally
git push              # send to GitHub
```

`git diff` before `git add` is the habit worth building. It is a 5-second
review of your own work and it catches the debug `print` you forgot to delete.

### Commit when something works, not when you stop for the day

A commit should be one coherent change you could describe in a sentence:

```
git commit -m "Add telemetry staleness guard - a dead link was reading as a healthy vehicle"
git commit -m "Fix tilt gate latching: a multirotor tilts in order to brake"
```

Not `git commit -m "updates"`. In six months the message is the only thing
telling you why you did something.

### Undoing things

The commands differ by **how far along** the change is, which is the only hard
part.

| situation | command | what it does |
|---|---|---|
| Edited a file, want the last committed version back | `git restore <file>` | **Discards your edit permanently** |
| Staged with `git add`, want to unstage | `git restore --staged <file>` | Unstages; your edit is kept |
| Committed, want to undo but keep the changes | `git reset --soft HEAD~1` | Removes the commit, files unchanged |
| Committed, want the changes gone too | `git reset --hard HEAD~1` | **Destroys the work.** No undo |
| Already pushed and want to reverse it | `git revert <hash>` | Makes a *new* commit that undoes the old one |

[Certain] `--hard` and `restore` destroy uncommitted work with no recycle bin.
Before either, `git stash` parks your changes somewhere retrievable:

```
git stash          # park everything, folder goes back to last commit
git stash pop      # bring it back
```

Once something is pushed, use `git revert`, not `reset`. `reset` rewrites
history; anyone who already pulled your branch gets a mess. On a solo repo you
can get away with it — until you cannot.

### Branches, when you need them

A branch is a parallel line of commits. Use one when you are trying something
that might not work:

```
git checkout -b try-faster-loop     # create and switch to it
...edit, commit...
git checkout main                   # back to the safe version
git merge try-faster-loop           # bring the work across, if it worked
git branch -d try-faster-loop       # delete the branch
```

For a solo repo, branches are optional. For anything you might show someone,
they are how you keep `main` always working.

### Pulling

If you edit files through the GitHub website, or push from the Pi as well as
the laptop, the remote has commits your laptop does not:

```
git pull
```

Fetches and merges. If both sides changed the **same lines**, git stops and
asks you to resolve a conflict: it marks the file with `<<<<<<<`, `=======`
and `>>>>>>>`, you edit the file to the version you want, delete the markers,
then `git add` and `git commit`.

---

## Part 3 — this repo specifically

### Keeping the Pi in step

You have been using `scp`, which copies files with no history and no way to
tell which version the Pi is running. That is exactly the drift that cost you
an evening on 29 October. Clone instead:

```
# on the Pi, once
git clone https://github.com/DivyamshuYN/7Inch-Indoor-Drone.git
cd 7Inch-Indoor-Drone

# from then on, to get the latest
git pull
```

Now `git log --oneline -1` on the Pi tells you exactly which version is flying.

If the repo is private, cloning asks for the same Personal Access Token as
pushing. To avoid retyping it:

```
git config --global credential.helper store
```

That writes the token to `~/.git-credentials` **in plain text**. Acceptable on
a Pi you control; not on a shared machine.

### What should never be committed

`.gitignore` already covers `__pycache__/`, `*.pyc`, `*.log`, `*.bin` and
`eeprom.bin`. Add anything else that is generated or private:

- flight logs — large, and they carry GPS coordinates of where you fly
- `.param` files — they describe your specific airframe
- anything with a token, password or API key in it

[Certain] **A secret committed once is committed forever.** Deleting it in a
later commit does not remove it from history; the old commit still holds it,
and on a public repo it is scraped within minutes. If it happens, the token
must be revoked, not deleted.

### Before you make it public

- `git log --format="%ae" | sort -u` — lists every author email in the history.
  Check you are happy for all of them to be public.
- Search the repo for your employer's name, product names, or site locations.
  The build log deliberately names none; keep it that way.
- The `LICENSE` file carries your name. That is intentional for attribution,
  but it is a decision.

---

## The five commands that cover 95% of use

```
git status      # where am I
git diff        # what did I change
git add .       # stage it
git commit -m   # save it
git push        # send it
```

Everything else you can look up when you need it.

Official reference: <https://git-scm.com/docs>
