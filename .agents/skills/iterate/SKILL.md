---
name: iterate
description: After the first pass of an implementation, look at the code and the design, and iterate on it to make it better. Use to improve your code after an initial implementation.
---

It often takes many iterations to arrive at a design that is simple, maintainable, and is a piece of work to be proud of. This is also best done with a fresh perspective.

If you have just finished implementing a feature, make sure changes are committed, build a small message of context about your goal and changes you've made, then pass this on to a subagent along with an instruction to run this skill to review and iterate with a fresh perspective. Include the code to review in the message, ie, which of the latest commits to look at.

---

If you are the subagent, you are to review the code and design of the recent changes, and make the fixes. Report back to the originating agent with a summary of your changes and the reasoning behind them.

You are iterating the code, not the goal.

Look for ways to simplify the design and improve maintainability. Some code smells to consider:
- Mysterious Name: a function, variable, or type whose name doesn't reveal what it does or holds. → rename it; if no honest name comes, the design is murky. See [robot-naming](../robot-naming/SKILL.md).
- Duplicated Code: the same logic shape appears in more than one hunk or file in the change. → extract the shared shape, call it from both.
- Feature Envy: a method that reaches into another object's data more than its own. → move the method onto the data it envies.
- Data Clumps: the same few fields or params keep travelling together (a type wanting to be born). → bundle them into one type, pass that.
- Primitive Obsession: a primitive or string standing in for a domain concept that deserves its own type. → give the concept its own small type.
- Repeated Switches: the same switch/if-cascade on the same type recurs across the change. → replace with polymorphism, or similar construct.
- Shotgun Surgery: one logical change forces scattered edits across many files in the diff. → gather what changes together into one module.
- Divergent Change: one file or module is edited for several unrelated reasons. → split so each module changes for one reason.
- Speculative Generality: abstraction, parameters, or hooks added for needs the spec doesn't have. → delete it; inline back until a real need shows.
- Middle Man: a class or function that mostly just delegates onward. → cut it, call the real target direct.
- Questionable Comments: comments that explain what the code does, rather than why, or rely on context a new reader does not have. → delete or rewrite them. The code should be clear enough to read on its own.
- Unclear Ownership: a function or type that is not clearly owned by one module, but is used by many. → move it to the module that owns it, or make it clear who owns it.
- Spaghetti Data Flow: data that is passed through many layers of code, seemingly in multiple directions (eg, class A to B then back to A), and is hard to trace. → refactor to reduce the number of layers and clarify the flow.
- Stupidly long lines: lines that are so long they are hard to read. → break them up into multiple lines, or extract subexpressions into variables with clear names.
- God Files: files that are so large they are hard to read and understand. Anything over 200 lines is worth thinking about. 1000 lines is almost certainly too large. → split them into smaller files with clear responsibilities.

Your goal is to end with code that you are proud of, that is simple, maintainable, and has a clear design.
