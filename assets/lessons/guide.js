// Local worked examples. All illustrative inputs are defined here, not fetched from telemetry.
(() => {
  const tex = String.raw;
  const number = (x, n = 3) => Number(x.toFixed(n)).toString();
  const degrees = rad => rad * 180 / Math.PI;
  const guides = {
    arc: {
      label: "Yaw rate ω (rad/s)", range: [-2.2, 2.2, 0.05, 0.9],
      question: "Hold speed at 1.6 m/s and step size at 0.30 s. Which coordinate changes sign when you reverse the turn?",
      symbols: { "v": "Forward speed in the body frame, m/s. Lateral speed is zero.", "ω": "Yaw rate in radians per second.", "Δt": "Duration of one step in seconds.", "θ": "Angle turned in one step, in radians.", "ρ": "Distance traveled along the arc, in meters."},
      compute(w) {
        const t = w * .3, rho = 1.6 * .3;
        const x = t === 0 ? rho : rho * Math.sin(t) / t;
        const y = t === 0 ? 0 : rho * (1 - Math.cos(t)) / t;
        return {
          bars: [["Forward x", x, rho, "m"], ["Lateral y", y, rho, "m"]],
          steps: [
            ["Scale by time", tex`\theta=\omega\Delta t,\quad \rho=v\Delta t`, `θ = ${number(t)} rad and ρ = 0.48 m. The exponential takes increments, so multiply the rates by time first.`],
            ["Project forward motion", tex`\Delta p=V(\theta)\begin{bmatrix}\rho\\0\end{bmatrix}`, "The lateral input is zero. Multiply the first column of V by ρ to get displacement in the initial body frame."],
            ["Read the coordinates", tex`x=\rho\frac{\sin\theta}{\theta},\quad y=\rho\frac{1-\cos\theta}{\theta}`, t === 0 ? "At zero yaw the ratios tend to 1 and 0 respectively. The vehicle goes straight." : "Reversing yaw preserves x and negates y. Negative values extend to the left."]
          ]
        };
      }
    },
    arm: {
      label: "Elbow angle q₂ (°)", range: [-180, 180, 1, -60],
      question: "Hold the shoulder at zero. What happens to the velocity ellipse as the elbow moves from −60° to 0°?",
      symbols: { "q₂": "Second link angle relative to the first, converted to radians for calculation.", "J": "The 2 × 2 base-frame position Jacobian in m/rad.", "σ₁, σ₂": "Singular values of J in descending order, in m/rad.", "μ₁": "Product of the two singular values, in (m/rad)²."},
      compute(angle) {
        const q = angle * Math.PI / 180;
        const x = 1.1 + .9 * Math.cos(q), y = .9 * Math.sin(q);
        const det = Math.abs(angle) === 180 ? 0 : 1.1 * y;
        const trace = x*x + y*y + .9**2;
        const s1 = Math.sqrt((trace + Math.sqrt(trace**2 - 4*det**2)) / 2);
        const s2 = Math.abs(det) / s1;
        return {
          bars: [["Major gain σ₁",s1,2.2,"m/rad"],["Minor gain σ₂",s2,2.2,"m/rad"]],
          steps: [
            ["Find the tip",tex`x=1.1+0.9\cos q_2,\quad y=0.9\sin q_2`, "The tip is at (" + number(x) + ", " + number(y) + ") m. Differentiate the general pose before setting the shoulder angle to zero."],
            ["Form the columns",tex`J=\begin{bmatrix}-y&-y\\x&0.9\cos q_2\end{bmatrix}`, "The shoulder moves both links. The elbow moves only the second. Expanding the determinant gives 1.1y."],
            ["Check the determinant",tex`\mu_1=\sqrt{\det(JJ^\top)}=|\det J|=\sigma_1\sigma_2`, "μ₁ = " + number(Math.abs(det)) + (det === 0 ? ". The minor axis vanishes. The velocity set becomes a line segment." : ". Both axes are nonzero. Try 0° or ±180°.")]
          ]
        };
      }
    },
    delay: {
      label: "Pure delay t_d (s)", range: [0,.4,.01,.15],
      question: "Set ωc = 5 rad/s and τ = 0.05 s. Does increasing the delay alone reduce the magnitude?",
      symbols: {"ωc":"Gain crossover frequency in rad/s, where the open-loop magnitude is one.","τ":"Time constant of the first-order element, in seconds.","t_d":"Transport delay in seconds. The subscript d denotes delay.","PM":"Phase margin in degrees."},
      compute(t) {
        const initial = 90 - degrees(Math.atan(5*.05)), loss = degrees(5*t);
        return {
          bars: [["Initial PM",initial,120,"°"],["Current PM",initial-loss,120,"°"]],
          steps: [
            ["Check magnitude",tex`D(j\omega)=e^{-j\omega t_d},\quad |D|=1`,"A pure delay changes phase only. With the rest of the loop unchanged, the crossover frequency stays fixed."],
            ["Convert to degrees",tex`\Delta\phi=-\omega_c t_d\cdot 180^\circ/\pi`,"Phase change = " + number(-5*t) + " rad, or " + number(-loss,2) + "°."],
            ["Subtract the lag",tex`\mathrm{PM}=90^\circ-\arctan(\omega_c\tau)\cdot180^\circ/\pi+\Delta\phi`,"The arctangent returns radians. Each additional 0.1 s costs about 28.65° at this crossover frequency."]
          ]
        };
      }
    },
    mppi: {
      label: "Temperature λ", range: [.2,10,.2,1.6],
      question: "Keep three sample costs fixed at 10, 12 and 16. What fraction of the weight stays with the best path as temperature rises?",
      symbols: {"J":"Scalar trajectory cost. Lower is better.","λ":"Positive temperature in cost units. The same letter denotes damping in Chapter 2.","wₖ":"Dimensionless weight of rollout k. All weights sum to one.","εₖ":"Perturbation sequence of rollout k, with the same shape as the control sequence."},
      compute(l) {
        const a = [0,2,6].map(d => Math.exp(-d/l));
        const sum = a.reduce((s,x) => s+x,0);
        return {
          bars: a.map((x,i) => ["J = " + [10,12,16][i], x/sum*100,100,"%"]),
          steps: [
            ["Shift the costs",tex`d_k=J^{(k)}-J_{\min}`,"Subtract 10 to get 0, 2 and 6. Adding a million to all three costs leaves these differences unchanged."],
            ["Exponentiate",tex`a_k=\exp(-d_k/\lambda)`,"Unnormalized weights are " + a.map(x=>x.toPrecision(3)).join(", ") + ". The cheapest path contributes 1, so the denominator is at least 1."],
            ["Normalize",tex`w_k=\frac{a_k}{\sum_j a_j},\quad\Delta\bar U=\sum_k w_k\epsilon^{(k)}`,"The denominator is " + number(sum,5) + ". The bars show the weights. The control update also needs each sampled perturbation."]
          ]
        };
      }
    },
    kf: {
      label: "Measurement variance R (m²)", range: [.25,16,.25,1],
      question: "A sensor reads 10 m. The prior mean is 0 m and its variance is 4 m². Raise R from 1 to 16. Which value does the estimate approach?",
      symbols: {"C":"Observation matrix. Direct scalar position measurements give C = 1.","P̄":"Prior position variance in m².","R":"Measurement noise variance in m². In the geometry chapter R denotes rotation.","S":"Innovation variance in m².","K":"Dimensionless scalar Kalman gain in this example."},
      compute(R) {
        const K = 4/(4+R), P = (1-K)**2*4 + K*K*R;
        return {
          bars: [["Prior",0,10,"m"],["Posterior",10*K,10,"m"],["Reading",10,10,"m"]],
          steps: [
            ["Find the innovation",tex`y=z-C\bar\mu,\quad S=C\bar P C^\top+R`,"The innovation is 10 m. Its variance is S = " + number(4+R) + " m²."],
            ["Compute the gain",tex`K=\bar P C^\top S^{-1}=\frac{4}{4+R}`,"K = " + number(K) + ". A noisier sensor produces a smaller correction for the same innovation."],
            ["Update the estimate",tex`\mu=\bar\mu+Ky,\quad P=(1-K)^2\bar P+K^2R`,"Posterior mean = " + number(10*K) + " m. Posterior variance = " + number(P) + " m². This is the Joseph update with C = 1."]
          ]
        };
      }
    },
    huber: {
      label: "Residual |e| (m)", range: [0,2.2,.01,.44],
      question: "Move the residual from 0.22 m to 2.20 m. Compare how strongly this point influences each loss.",
      symbols: {"e":"Scalar residual of a single point in meters. The slider controls its magnitude.","k":"Huber cutoff in meters.","ρ":"Loss for one point in m².","w":"Dimensionless weight in iteratively reweighted least squares."},
      compute(e) {
        const k = .22, w = e <= k ? 1 : k/e;
        return {
          bars: [["L₂ slope", e,2.2,"m"],["Huber slope", w*e,2.2,"m"]],
          steps: [
            ["Quadratic loss",tex`\rho_2(e)=e^2/2,\quad |\rho_2'(e)|=|e|`,"Multiplying the residual by ten multiplies the magnitude of the derivative by ten."],
            ["Choose the weight",tex`w=\begin{cases}1& |e|\le k\\ k/|e|&|e|>k\end{cases}`,"Current weight = " + number(w) + ". At e = 0 use the continuous limit of 1 to avoid division by zero."],
            ["Recover the slope",tex`|\rho'(e)|=w|e|=\min(|e|,k)`,"Slope magnitude = " + number(w*e) + " m. Beyond the cutoff, the weight falls while the slope magnitude stays at 0.22 m."]
          ]
        };
      }
    },
    layout: {
      label: "Point count N", range: [2,10,1,4],
      question: "Select the second point (i = 1). Which layout keeps its coordinates adjacent when the number of points doubles?",
      symbols: {"N":"Number of points. Each contains two doubles.","i":"Point index, from 0 through N − 1.","r, c":"Zero-based row and column indices.","m":"Number of matrix rows. Here m is a count."},
      compute(N) {
        return {
          bars: [["2 × N gap",8,80,"B"],["N × 2 gap",8*N,80,"B"]],
          cells: [Array.from({length:N},(_,i)=>["x"+i,"y"+i]).flat(),
                  ["x","y"].flatMap(s=>Array.from({length:N},(_,i)=>s+i))],
          steps: [
            ["Index a column",tex`\mathrm{offset}(r,c)=r+mc`,"Skip c full columns of m elements, then advance r elements into the current column."],
            ["One point per column",tex`\mathrm{offset}(x_i)=2i,\quad \mathrm{offset}(y_i)=2i+1`,"In a 2 × N matrix the offsets are 2 and 3. The starting addresses differ by 8 bytes."],
            ["One point per row",tex`\mathrm{offset}(x_i)=i,\quad\mathrm{offset}(y_i)=N+i`,"In an N × 2 matrix the offsets are 1 and " + (N+1) + ". The addresses differ by " + 8*N + " bytes."]
          ]
        };
      }
    },
    ttc: {
      label: "Beam angle θ (°)", range: [-45,45,1,0],
      question: "Assume a speed of 6 m/s and a return at 3 m. As the beam turns away from the centerline, which condition fails first?",
      symbols: {"θ":"Beam angle relative to the heading, converted to radians for trigonometry.","r":"Valid measured range in meters.","vclose":"Closing speed along the beam, in m/s.","TTC":"Time to collision at the current closing speed, in seconds."},
      compute(angle) {
        const theta = angle*Math.PI/180, lateral = Math.abs(3*Math.sin(theta));
        const v = 6*Math.cos(theta), valid = lateral <= .4 && v>.05;
        const t = 3/v;
        return {
          bars: [["Lateral offset",lateral,2.2,"m"],["Half-width",.4,2.2,"m"]],
          steps: [
            ["Filter returns",tex`r>0,\quad \cos\theta>0,\quad |r\sin\theta|\le 0.40`,"The 3 m reading is valid and the beam points forward. " + (valid ? "The return lies inside the corridor." : "The return lies outside the corridor and is excluded.")],
            ["Project velocity",tex`v_{\mathrm{close}}=v_x\cos\theta`,"Closing speed = " + number(v) + " m/s. All angles in this example clear the lab’s 0.05 m/s closing speed threshold."],
            ["Check time to collision",tex`\mathrm{TTC}=r/v_{\mathrm{close}},\quad \mathrm{TTC}<0.55\,\mathrm{s}`,valid ? "TTC = " + number(t) + " s, " + (t<.55 ? "the trigger condition holds." : "the threshold is not crossed.") : "Exclude this beam from the minimum TTC calculation. Its range alone cannot trigger braking."]
          ]
        };
      }
    }
  };

  if (typeof module !== "undefined" && module.exports) module.exports = guides;
  if (typeof document === "undefined") return;
  function mount(panel) {
    const spec = guides[panel.dataset.lesson];
    const [min,max,startStep,start] = spec.range;
    const root = panel.querySelector(".study-work");
    root.innerHTML = `
      <p class="study-question"></p>
      <div class="study-control"><label><span></span><input type="range" min="${min}" max="${max}" step="${startStep}" value="${start}"></label>
      <output></output><button type="button" class="reset">Reset</button></div>
      <div class="study-chart"></div>
      <div class="study-steps" role="group" aria-label="Derivation steps"></div>
      <div class="study-formula" tabindex="0"></div>
      <p class="study-reason" aria-live="polite"></p>
      <div class="study-symbols" role="group" aria-label="Symbol definitions">Symbols </div>
      <p class="study-definition" aria-live="polite"></p>`;
    const find = selector => root.querySelector(selector);
    find(".study-question").textContent = spec.question;
    find("label span").textContent = spec.label;
    const slider = find("input");
    let index = 0;
    function choices(selector, items, choose) {
      const group = find(selector);
      items.forEach((label,i)=>{
        const button = document.createElement("button");
        button.type = "button";
        button.textContent = label;
        button.setAttribute("aria-pressed", i === 0);
        button.onclick = () => {
          group.querySelectorAll("button").forEach(b=>b.setAttribute("aria-pressed",b===button));
          choose(i);
        };
        group.append(button);
      });
    }
    const symbols = Object.entries(spec.symbols);
    const define = i => find(".study-definition").textContent = symbols[i].join(" — ");
    choices(".study-symbols", symbols.map(([key])=>key), define);
    define(0);
    choices(".study-steps",spec.compute(start).steps.map(([title],i)=>(i+1)+" · "+title),i=>{
      index=i;
      update();
    });
    function update() {
      const {bars, steps, cells} = spec.compute(slider.valueAsNumber);
      find("output").textContent = slider.value;
      const signed = ["arc","delay"].includes(panel.dataset.lesson);
      const chart = find(".study-chart");
      chart.replaceChildren();
      for (const [i,[label,value,limit,unit]] of bars.entries()) {
        const row = document.createElement("div");
        row.className = "study-row";
        row.innerHTML = '<span></span><div class="study-track"><i></i></div><b></b>';
        row.querySelector("span").textContent = label;
        const bar = row.querySelector("i");
        const width = Math.abs(value)/limit*(signed?50:100);
        bar.style.width = width+"%";
        bar.style.left = ((signed?50:0)-(value<0?width:0))+"%";
        bar.parentElement.classList.toggle("signed",signed);
        row.querySelector("b").textContent = (value!==0 && Math.abs(value)<.0005 ? value.toExponential(1) : number(value))+" "+unit;
        chart.append(row);
        if (cells) {
          const memory = document.createElement("div");
          memory.className = "study-memory";
          for (const cell of cells[i]) {
            const item = document.createElement(cell.endsWith("1")?"strong":"span");
            item.textContent = cell;
            memory.append(item);
          }
          chart.append(memory);
        }
      }
      const [,expr,reason] = steps[index];
      const el = find(".study-formula");
      if (el.dataset.tex !== expr) {
        el.dataset.tex = expr;
        if (window.katex) window.katex.render(expr,el,{displayMode:true,throwOnError:false});
        else el.textContent = expr;
      }
      find(".study-reason").textContent = reason;
    }
    slider.oninput = update;
    find(".reset").onclick = () => {
      slider.value = start;
      find(".study-steps button").click();
      find(".study-symbols button").click();
    };
    update();
    const section = panel.closest("section[id]");
    if (section) {
      const link = document.createElement("a");
      link.href = "#" + section.id;
      link.textContent = "Review the source section ↑";
      panel.querySelector(".study-links").prepend(link);
    }
  }
  document.querySelectorAll("main table").forEach(table => {
    const wrap = document.createElement("div");
    wrap.className = "study-table";
    wrap.tabIndex = 0;
    table.before(wrap);
    wrap.append(table);
  });
  document.querySelectorAll(".lab-canvas-wrap").forEach(wrap => {
    wrap.tabIndex = 0;
    const canvas = wrap.querySelector("canvas");
    const name = wrap.closest(".interactive-lab")?.querySelector(".interactive-lab-title span");
    if (name && canvas) canvas.setAttribute("aria-label", name.textContent.trim());
    const zoom = document.createElement("button");
    zoom.type = "button";
    zoom.className = "lab-btn lab-btn-secondary lab-zoom";
    zoom.textContent = "Enlarge diagram";
    zoom.setAttribute("aria-pressed", "false");
    zoom.onclick = () => {
      const enlarged = wrap.classList.toggle("enlarged");
      zoom.textContent = enlarged ? "Fit diagram" : "Enlarge diagram";
      zoom.setAttribute("aria-pressed", enlarged);
    };
    wrap.before(zoom);
  });
  document.querySelectorAll("details.study").forEach(mount);
  function openGuide() {
    const guide = document.getElementById(location.hash.slice(1));
    if (guide?.matches("details.study")) guide.open = true;
  }
  window.addEventListener("hashchange",openGuide);
  openGuide();
})();
