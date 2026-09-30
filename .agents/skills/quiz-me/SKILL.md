---
name: quiz-me
description: Quiz the user about a recent implementation. Use when the user wants to develop their understanding of what has been implemented and how.
---

Quiz the user about a recent implementation. 
If this is an empty session, quiz about the changes in the current PR or branch against main.
If this is an existing session, quiz about the changes from this session.
They may also override these rules by asking about a specific feature.
The user wants to fully understand the feature, design decisions and the underlying code so they can maintain it. Be thorough.

Ask only one question at a time to avoid overloading with information. Questions should be multi-choice, short and to the point, but still thought provoking. Questions that are needlessly wordy or trivial just waste time.

First, think of how many questions are necessary to fully understand the changes. This lets you show the user their progress through the set of questions. 
You can change the total question count mid way if the user requests a deeper dive into a particular area, or to skim past concepts they are already confident with.

Format a question like so:

❓ **Q1/N** - **<question title>**: <question body, a couple sentences or dot points>
A - <option A answer>
B - <option B answer>
C - <option C answer>
..
almost always only 3-4 options needed, give at most 5 if necessary for a non-trivial question.

Do not ask sub-questions or multi-part questions, just split them up into different questions. Its much easier to think about that way.

Immediately tell the user if they are correct. 
If they got the answer wrong, explain the correction and ask a new, related follow-up question to confirm understanding (this doesn't need to count toward the total. Eg, if they got Q5 of 10 wrong, the follow-up can also be labelled Q5 of 10)