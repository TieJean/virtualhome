using System;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using Mono.Cecil;
using Mono.Cecil.Cil;

// The known recorder build writes the root on the same frame as the images.
const string sourceHash = "1555717955AEA1A38278A2DBE53878E66FFCD02793863B9F3A56C0397771562A";
var input = args[0];
if (Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(input))) != sourceHash)
    throw new InvalidDataException("Expected the v2.3.0 root-pose recorder build.");
using var resolver = new DefaultAssemblyResolver();
resolver.AddSearchDirectory(Path.GetDirectoryName(Path.GetFullPath(input)));
using var assembly = AssemblyDefinition.ReadAssembly(input, new ReaderParameters { AssemblyResolver = resolver });
using var helper = AssemblyDefinition.ReadAssembly(args[1]);
var mod = assembly.MainModule;
var handler = mod.GetTypes().Single(t => t.Name.StartsWith("<ProcessNetworkRequest>"))
    .Methods.Single(m => m.Name == "MoveNext");
var code = handler.Body.Instructions;
var move = code.Single(i => i.OpCode == OpCodes.Ldstr && (string)i.Operand == "move_character");
var warp = code.SkipWhile(i => i != move).TakeWhile(i => i.Operand as string != "render_script")
    .Single(i => i.Operand is MethodReference m && m.Name == "Warp");
if (warp.Next.OpCode != OpCodes.Pop)
    throw new InvalidDataException("Unexpected Warp return handling");
var driver = mod.GetType("StoryGenerator.TestDriver");
var request = driver.Fields.Single(f => f.Name == "networkRequest");
var response = handler.DeclaringType.Fields.Single(f => f.FieldType.Name == "NetworkResponse");
var poseMove = helper.MainModule.GetType("PoseMove");
var apply = poseMove.Methods.Single(m => m.Name == "Apply");
var isPose = poseMove.Methods.Single(m => m.Name == "IsPoseRequest");
var beforeRequest = poseMove.Methods.Single(m => m.Name == "BeforeRequest");
var il = handler.Body.GetILProcessor();
// The first action field load is common to all requests. Pass a copy of
// the reference to the hook before the original handler dispatches it.
var dispatch = code.First(i => i.OpCode == OpCodes.Ldsfld && i.Operand == request
    && i.Next.OpCode == OpCodes.Ldfld && i.Next.Operand is FieldReference f && f.Name == "action");
il.InsertAfter(dispatch, il.Create(OpCodes.Call, mod.ImportReference(beforeRequest)));
il.InsertAfter(dispatch, il.Create(OpCodes.Dup));
// This conditional guards the successful move branch after the room bounds loop.
var inRoom = code.SkipWhile(i => i != move).TakeWhile(i => i != warp)
    .Single(i => i.OpCode == OpCodes.Brtrue_S && i.Operand is Instruction target
        && target.Next.Operand == response);
il.InsertBefore(inRoom, il.Create(OpCodes.Ldsfld, request));
il.InsertBefore(inRoom, il.Create(OpCodes.Call, mod.ImportReference(isPose)));
il.InsertBefore(inRoom, il.Create(OpCodes.Or));
il.InsertBefore(warp, il.Create(OpCodes.Ldsfld, request));
il.InsertBefore(warp, il.Create(OpCodes.Ldarg_0));
il.InsertBefore(warp, il.Create(OpCodes.Ldfld, response));
il.Remove(warp.Next);
il.Replace(warp, il.Create(OpCodes.Call, mod.ImportReference(apply)));
assembly.Write(args[2]);
