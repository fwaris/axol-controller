# Rust and F# for AI Assisted Software Development

As AI takes on more of the work of writing code, we gain more freedom to choose the language that fits the job. Familiarity still matters for reviewing and maintaining software, but the effort of learning syntax becomes less of a constraint. We can give more weight to performance, correctness and the shape of the application.

Rust and F# make an interesting pair in that world.

For demanding backend processing, Rust offers native performance, precise control over memory and no garbage collector. Its ownership system catches many memory and concurrency errors at compile time. Those properties make it a strong candidate for compute-intensive services and pipelines where latency or memory consumption matters. [Rust overview](https://rust-lang.org/)

For general application development, F# offers a compelling balance: practical .NET performance, immutable data by default, strong static typing and a style that encourages small, pure functions. Pure functions reduce the amount of hidden state we must reason about. Records and discriminated unions make domain rules explicit, helping prevent invalid combinations of data. Type inference keeps those protections concise. [F# overview](https://learn.microsoft.com/en-us/dotnet/fsharp/what-is-fsharp), [functional programming concepts](https://learn.microsoft.com/en-us/dotnet/fsharp/tutorials/functional-programming-concepts)

That combination makes F# an attractive target for LLMs. My expectation is that explicit types and simpler state reduce some debugging and repair work, while compact code leaves more room for useful context.

There is evidence for the compactness argument. Martin Alderson's January 2026 comparison of Rosetta Code solutions, using a GPT-4 tokenizer, found F# and Haskell close to concise dynamic languages in token efficiency. It was an informal source-code analysis; defect rates and total agent costs were outside its scope. [Token-efficiency analysis](https://martinalderson.com/posts/which-programming-languages-are-most-token-efficient/)

F# also reaches well beyond backend logic. It has built-in asynchronous workflows and access to .NET libraries, plus browser development through [Fable](https://fable.io/docs/) and [Bolero](https://fsbolero.io/), desktop applications through [Avalonia.FuncUI](https://fsharp.org/use/desktop-apps/), and mobile applications through [Fabulous and .NET MAUI](https://fabulous-dev.github.io/Fabulous/docs/maui/get-started/).

## Shared Roots in OCaml

The connection between these languages runs deeper than their usefulness. F# began by adapting OCaml's core ideas to .NET. Rust draws on several traditions, including OCaml and Standard ML for algebraic data types, pattern matching and type inference, and C++ for systems programming concepts. [F# history](https://fsharp.org/history/hopl-final/hopl-fsharp.pdf), [Rust's influences](https://doc.rust-lang.org/reference/influences.html)

F# discriminated unions and Rust enums therefore support a similar way of thinking: model the possible states explicitly, then use pattern matching to handle them. That creates useful continuity when designing components across both languages.

I would use F# broadly for application logic and user experiences, and introduce Rust where profiling justifies tighter control over performance. AI gives us more freedom to make that choice around the needs of each component.
