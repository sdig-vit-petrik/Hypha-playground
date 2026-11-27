#pragma once

// A test double, not part of the Arena SDK and not derived from its headers: the subset of
// GenICam (GenApi) that the driver calls, with the names and signatures of its call sites in
// arena_camera_ros. The double sits behind the include paths of the SDK (<ArenaApi.h>,
// <GenApi/GenApi.h>, <GenApiCustom.h>), so that the port's sources compile unchanged against
// either.

#include <cstdint>
#include <exception>
#include <string>

namespace GenICam {

class gcstring
{
  public:
    gcstring() = default;
    gcstring(const char* text) : text_(text) {}
    gcstring(const std::string& text) : text_(text) {}

    const char* c_str() const { return text_.c_str(); }
    operator std::string() const { return text_; }

  private:
    std::string text_;
};

class GenericException : public std::exception
{
  public:
    GenericException(const char* description, const char* /*file*/, unsigned /*line*/)
        : description_(description)
    {
    }

    const char* GetDescription() const { return description_.c_str(); }
    const char* what() const noexcept override { return description_.c_str(); }

  private:
    std::string description_;
};

struct TimeoutException : GenericException { using GenericException::GenericException; };
struct AccessException : GenericException { using GenericException::GenericException; };
struct OutOfRangeException : GenericException { using GenericException::GenericException; };
struct LogicalErrorException : GenericException { using GenericException::GenericException; };

}  // namespace GenICam

namespace GenApi {

enum EAccessMode { NI, NA, WO, RO, RW };

// Virtual bases, as in GenApi: a node is an INode and the interface of its type at once.
class IBase
{
  public:
    virtual EAccessMode GetAccessMode() const = 0;
    virtual ~IBase() = default;
};

class INode : public virtual IBase {};

class IInteger : public virtual IBase
{
  public:
    virtual int64_t GetValue() = 0;
    virtual void    SetValue(int64_t value) = 0;
    virtual int64_t GetMin() = 0;
    virtual int64_t GetMax() = 0;
};

class IFloat : public virtual IBase
{
  public:
    virtual double GetValue() = 0;
    virtual void   SetValue(double value) = 0;
    virtual double GetMin() = 0;
    virtual double GetMax() = 0;
};

class IBoolean : public virtual IBase
{
  public:
    virtual bool GetValue() = 0;
    virtual void SetValue(bool value) = 0;
};

class IString : public virtual IBase
{
  public:
    virtual GenICam::gcstring GetValue() = 0;
    virtual void              SetValue(const GenICam::gcstring& value) = 0;
};

class IEnumeration : public virtual IBase {};
class ICommand : public virtual IBase
{
  public:
    virtual void Execute() = 0;
};

class INodeMap
{
  public:
    virtual INode* GetNode(const GenICam::gcstring& name) const = 0;
    virtual ~INodeMap() = default;
};

inline bool IsReadable(const IBase* node)
{
    return node != nullptr && (node->GetAccessMode() == RO || node->GetAccessMode() == RW);
}

inline bool IsWritable(const IBase* node)
{
    return node != nullptr && (node->GetAccessMode() == WO || node->GetAccessMode() == RW);
}

// The smart pointer of GenApi: a dynamic cast of any node, null when the node has another type.
template <class T>
class CPointer
{
  public:
    CPointer() = default;
    template <class U>
    CPointer(U* node) : pointer_(dynamic_cast<T*>(node))
    {
    }

    T*   operator->() const { return pointer_; }
    operator T*() const { return pointer_; }
    bool operator!() const { return pointer_ == nullptr; }

  private:
    T* pointer_ = nullptr;
};

using CIntegerPtr = CPointer<IInteger>;
using CFloatPtr = CPointer<IFloat>;
using CBooleanPtr = CPointer<IBoolean>;
using CStringPtr = CPointer<IString>;
using CEnumerationPtr = CPointer<IEnumeration>;

}  // namespace GenApi
