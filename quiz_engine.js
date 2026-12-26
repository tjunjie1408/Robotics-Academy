<script>
(() => {
  const PAGE_KEY = "robotics_academy_quiz_v1::" + (window.location.pathname.split("/").pop() || "index.html");

  function renderMath(el) {
    if (typeof window.renderMathInElement === "function") {
      try {
        window.renderMathInElement(el, {
          delimiters: [
            { left: "$$", right: "$$", display: true },
            { left: "$", right: "$", display: false },
            { left: "\\(", right: "\\)", display: false },
            { left: "\\[", right: "\\]", display: true }
          ],
          throwOnError: false
        });
      } catch (_err) {
        // Leave text readable if auto-render is unavailable
      }
    }
  }

  // Quiz strings mix TeX, emphasis and C++ templates such as unique_ptr<Msg>.
  // Escape first so the browser cannot interpret type parameters as elements.
  function formatText(value) {
    const span = document.createElement("span");
    span.textContent = value;
    return span.innerHTML
      .replace(/&lt;(\/?strong)&gt;/g, "<$1>")
      .replace(/\x60([^\x60]+)\x60/g, "<code>$1</code>")
      .replace(/\*\*(.+?)\*\*/g, "<strong>$1</strong>");
  }

  function loadState() {
    try {
      return JSON.parse(localStorage.getItem(PAGE_KEY) || "{}");
    } catch (_err) {
      return {};
    }
  }

  function saveState(state) {
    try {
      localStorage.setItem(PAGE_KEY, JSON.stringify(state));
    } catch (_err) {
      // Ignore storage quota / privacy mode errors
    }
  }

  function updateScoreBar(quizzes, state) {
    const bar = document.getElementById("chapter-quiz-score-bar");
    if (!bar) return;
    let correct = 0;
    let answered = 0;
    quizzes.forEach((fs) => {
      const qid = fs.dataset.quizId;
      const entry = state[qid];
      if (entry && typeof entry.selected === "number") {
        answered += 1;
        if (entry.correct) correct += 1;
      }
    });
    const total = quizzes.length;
    const textEl = bar.querySelector(".score-text");
    const progEl = bar.querySelector("progress");
    if (textEl) {
      textEl.textContent = `Chapter Quiz Progress: Answered ${answered}/${total} · Correct ${correct}/${total}`;
    }
    if (progEl) {
      progEl.max = Math.max(total, 1);
      progEl.value = correct;
    }
  }

  function gradeQuestion(fs, data, selectedIdx, state, persist) {
    const qid = fs.dataset.quizId;
    const optLabels = fs.querySelectorAll("label.quiz-option");
    optLabels.forEach((lbl) => {
      lbl.classList.remove("is-correct", "is-wrong");
    });

    const fb = fs.querySelector(".quiz-feedback");
    if (selectedIdx === null || Number.isNaN(selectedIdx)) {
      fb.className = "quiz-feedback show warn";
      fb.textContent = "Please select an option before checking.";
      return;
    }

    const isCorrect = selectedIdx === data.answer;
    optLabels.forEach((lbl, idx) => {
      if (idx === data.answer) lbl.classList.add("is-correct");
      else if (idx === selectedIdx && !isCorrect) lbl.classList.add("is-wrong");
    });

    const letters = ["A", "B", "C", "D", "E", "F"];
    const summary = formatText(data.summary || "");
    let html = isCorrect
      ? `<strong>✓ Correct (Selected ${letters[selectedIdx]})</strong>: ${summary}`
      : `<strong>✗ Incorrect (You selected ${letters[selectedIdx]}; correct answer is ${letters[data.answer]})</strong>: ${summary}`;

    if (Array.isArray(data.explanations) && data.explanations.length > 0) {
      html += `<ul class="quiz-opt-breakdown">`;
      data.explanations.forEach((exp, idx) => {
        const tag = idx === data.answer ? " (Correct)" : "";
        html += `<li><strong>${letters[idx]}${tag}:</strong> ${formatText(exp)}</li>`;
      });
      html += `</ul>`;
    }

    fb.className = `quiz-feedback show ${isCorrect ? "pass" : "fail"}`;
    fb.innerHTML = html;
    renderMath(fb);

    if (persist) {
      state[qid] = { selected: selectedIdx, correct: isCorrect };
      saveState(state);
    }
  }

  function initQuizzes() {
    const quizzes = Array.from(document.querySelectorAll("fieldset.robotics-quiz"));
    if (quizzes.length === 0) return;

    const state = loadState();

    if (!document.getElementById("chapter-quiz-score-bar")) {
      const bar = document.createElement("div");
      bar.id = "chapter-quiz-score-bar";
      bar.className = "quiz-score-bar";
      bar.innerHTML = `
        <div>
          <span class="score-text">Chapter Quiz Progress: Answered 0/${quizzes.length} · Correct 0/${quizzes.length}</span>
          &nbsp;<progress max="${quizzes.length}" value="0"></progress>
        </div>
        <button type="button" class="lab-btn lab-btn-secondary" id="reset-chapter-quiz-btn">Reset Chapter Quiz</button>
      `;
      quizzes[0].parentNode.insertBefore(bar, quizzes[0]);
      bar.querySelector("#reset-chapter-quiz-btn").addEventListener("click", () => {
        Object.keys(state).forEach((k) => delete state[k]);
        saveState(state);
        quizzes.forEach((fs) => {
          fs.querySelectorAll('input[type="radio"]').forEach((r) => (r.checked = false));
          fs.querySelectorAll("label.quiz-option").forEach((l) => l.classList.remove("is-correct", "is-wrong"));
          const fb = fs.querySelector(".quiz-feedback");
          if (fb) {
            fb.className = "quiz-feedback";
            fb.innerHTML = "";
          }
        });
        updateScoreBar(quizzes, state);
      });
    }

    quizzes.forEach((fs, qIndex) => {
      const qid = fs.dataset.quizId || `q_${qIndex}`;
      fs.dataset.quizId = qid;
      const payloadEl = fs.querySelector("script.quiz-data");
      if (!payloadEl) return;
      let data;
      try {
        data = JSON.parse(payloadEl.textContent);
      } catch (err) {
        console.error("Invalid quiz JSON for", qid, err);
        return;
      }

      const letters = ["A", "B", "C", "D", "E", "F"];
      const legend = document.createElement("legend");
      legend.innerHTML = formatText(data.prompt);
      fs.appendChild(legend);

      const optsDiv = document.createElement("div");
      optsDiv.className = "quiz-options";
      data.options.forEach((optText, idx) => {
        const lbl = document.createElement("label");
        lbl.className = "quiz-option";
        const radio = document.createElement("input");
        radio.type = "radio";
        radio.name = qid;
        radio.value = String(idx);
        const span = document.createElement("span");
        span.className = "opt-label";
        span.innerHTML = `<strong>${letters[idx]}.</strong> ${formatText(optText)}`;
        lbl.appendChild(radio);
        lbl.appendChild(span);
        optsDiv.appendChild(lbl);
      });
      fs.appendChild(optsDiv);

      const actions = document.createElement("div");
      actions.className = "quiz-actions";
      const submitBtn = document.createElement("button");
      submitBtn.type = "button";
      submitBtn.textContent = "Check Answer & Show Derivation";
      actions.appendChild(submitBtn);
      fs.appendChild(actions);

      const fb = document.createElement("div");
      fb.className = "quiz-feedback";
      fb.setAttribute("aria-live", "polite");
      fs.appendChild(fb);

      renderMath(fs);

      // Leave the capstone and persisted grading contract unchanged.
      if (!qid.startsWith("cap_")) {
        const practice = document.createElement("button");
        practice.type = "button";
        practice.className = "lab-btn-secondary quiz-practice";
        practice.textContent = "Try without scoring";
        actions.prepend(practice);
        practice.addEventListener("click", () => {
          const checked = fs.querySelector("input:checked");
          fs.querySelectorAll(".quiz-option").forEach(label => label.classList.remove("is-correct", "is-wrong"));
          const ok = checked && Number(checked.value) === data.answer;
          fb.className = "quiz-feedback show " + (ok ? "pass" : "warn");
          fb.textContent = !checked ? "Select an option first." : ok
            ? "Correct. Use Check Answer to save this choice and see the derivation."
            : "Try again or choose Check Answer for the full explanation. Your score is unchanged.";
        });
      }
      optsDiv.addEventListener("change", () => {
        optsDiv.querySelectorAll("label").forEach(label => label.classList.remove("is-correct", "is-wrong"));
        fb.className = "quiz-feedback";
        fb.replaceChildren();
      });

      submitBtn.addEventListener("click", () => {
        const checked = fs.querySelector(`input[name="${CSS.escape(qid)}"]:checked`);
        const idx = checked ? parseInt(checked.value, 10) : null;
        gradeQuestion(fs, data, idx, state, true);
        updateScoreBar(quizzes, state);
      });

      if (state[qid] && typeof state[qid].selected === "number") {
        const radio = fs.querySelector(`input[name="${CSS.escape(qid)}"][value="${state[qid].selected}"]`);
        if (radio) {
          radio.checked = true;
          gradeQuestion(fs, data, state[qid].selected, state, false);
        }
      }
    });

    updateScoreBar(quizzes, state);
  }

  function initRangeFallbacks() {
    if (window.CSS && CSS.supports("accent-color", "auto")) return;
    document.querySelectorAll('input[type="range"]').forEach((slider) => {
      const sync = () => {
        const min = parseFloat(slider.min || "0");
        const max = parseFloat(slider.max || "100");
        const val = parseFloat(slider.value || "0");
        const pct = max > min ? ((val - min) / (max - min)) * 100 : 0;
        slider.style.setProperty("--progress", `${pct}%`);
      };
      sync();
      slider.addEventListener("input", sync);
    });
  }

  function initialize() {
    document.querySelectorAll(".interactive-lab-desc, .lab-controls label").forEach(renderMath);
    initQuizzes();
    initRangeFallbacks();
  }
  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", initialize);
  else initialize();
})();
</script>
