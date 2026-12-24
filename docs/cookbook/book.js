for (const e of document.querySelectorAll(".math")) {
  const s = e.textContent, big = s.startsWith("$$");
  katex.render(big ? s.slice(2, -2) : s.slice(1, -1), e, { displayMode: big, throwOnError: false });
}
const nav = document.querySelector("nav.book"), here = nav.querySelector(".here");
if (here) nav.scrollTop = here.offsetTop - nav.clientHeight / 2;
document.body.dataset.done = 1;
