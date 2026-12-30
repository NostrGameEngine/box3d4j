const button = document.querySelector("#open");
const label = button.querySelector("span");
const error = document.querySelector("[role=alert]");

async function openExamples() {
    const controller = new AbortController();
    button.disabled = true;
    label.textContent = "Loading examples…";
    try {
        const [engine, runtime] = await Promise.all([import("./launcher.js"), import("./runtime.js")]);
        const assets = await runtime.indexAssets();
        const [game] = await Promise.all([
            runtime.loadRuntime(),
            runtime.preload(assets, controller.signal, (done, total) => {
                if (controller.signal.aborted) return;
                label.textContent = "Loading assets · " + Math.floor(100 * done / total) + "%";
            })
        ]);
        label.textContent = "Preparing scene…";
        await engine.default({ ScreenOrientation: "landscape" }, game, () => {
            document.body.classList.add("running");
            engine.reveal();
        });
    } catch (cause) {
        controller.abort();
        console.error(cause);
        document.body.classList.remove("running");
        document.querySelector("#jme").style.visibility = "hidden";
        error.hidden = false;
        error.textContent = "Could not load the examples. Use a browser with WebGL 2 and WebAssembly GC.";
        label.textContent = "Reload page";
        button.disabled = false;
        button.addEventListener("click", () => location.reload(), { once: true });
    }
}
button.addEventListener("click", openExamples, { once: true });
